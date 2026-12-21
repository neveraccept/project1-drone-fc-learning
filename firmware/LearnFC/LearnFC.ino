// ============================================================================
//
//  Phần cứng: ESP32 + ICM-20602 (SPI) + BMP388 (I2C) + receiver SBUS + 4 ESC PWM.
//  Chế độ bay: ANGLE, ALT HOLD, và FAILSAFE (tự hạ khi mất sóng).
//
//  Chia việc cho 2 nhân của ESP32 (FreeRTOS):
//     nhân 1: control_task  500 Hz  IMU -> Kalman -> PID -> mixer -> ESC
//     nhân 0: rc_task       500 Hz  giải mã SBUS
//     nhân 0: baro_task     100 Hz  đọc BMP388, in debug
//
//  !!! CHƯA BAY THỬ. Lần đầu nạp hãy THÁO CÁNH. Xem README.md đi kèm. !!!
// ============================================================================

#include "config.h"
#include "attitude_kf.h"
#include "altitude_kf.h"
#include "pid.h"
#include "mixer.h"
#include "icm20602.h"
#include "bmp388.h"
#include "sbus.h"
#include "esc_pwm.h"

enum FlightMode { MODE_ANGLE = 0, MODE_ALT_HOLD = 1, MODE_FAILSAFE = 2 };

// ---- Dữ liệu dùng chung giữa các task (mỗi nhóm một mutex) -----------------
static SemaphoreHandle_t mtx_rc, mtx_baro, mtx_dbg;
static int   shared_rc_ch[17];
static bool  shared_rc_ok = false;
static float shared_baro_m = 0.0f;
static bool  baro_ok = false;

// Bản chụp để in debug (control_task ghi, baro_task đọc)
struct DebugSnap {
  float roll, pitch, roll_sp, pitch_sp, alt_cm, vz_cms, climb_sp;
  int ch[17], esc[4], mode;
  bool armed, rc_ok;
  uint32_t loop_us;
};
static DebugSnap dbg;

// ---- Bộ lọc và bộ điều khiển ------------------------------------------------
static AngleKalman    kf_roll, kf_pitch;
static AltitudeKalman kf_alt;
static Pid pid_rate_roll, pid_rate_pitch, pid_rate_yaw;
static Pid pid_tilt_roll, pid_tilt_pitch, pid_climb;


// Đổi giá trị 1000-2000 của công tắc thành nấc 0 / 1 / 2
static int switch_pos(int v) {
  if (v > 1900 && v < 2100) return 2;
  if (v > 1400 && v < 1600) return 1;
  return 0;
}

static void pid_reset_all() {
  pid_rate_roll.reset();  pid_rate_pitch.reset();  pid_rate_yaw.reset();
  pid_tilt_roll.reset();  pid_tilt_pitch.reset();  pid_climb.reset();
}


// ============================================================================
//  control_task - nhân 1, 500 Hz
// ============================================================================
void control_task(void *) {
  // Trạng thái của vòng điều khiển (chỉ task này dùng)
  int   ch[17] = {0};
  bool  rc_ok = false, rc_ok_prev = false, armed = false;
  int   arm_sw_prev = 2;      // = 2 để cắm pin lúc công tắc đang bật cũng không tự arm
  int   mode = MODE_ANGLE, mode_prev = MODE_ANGLE;
  float roll_sp = 0, pitch_sp = 0, yaw_rate_sp = 0, climb_sp = 0;
  float baro_m = 0;
  int   throttle = ESC_IDLE;
  uint32_t failsafe_start_ms = 0, t_prev_us = micros();

  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    uint32_t t_now = micros();
    uint32_t loop_us = t_now - t_prev_us;
    t_prev_us = t_now;

    // ---------- 1. Cảm biến và ước lượng trạng thái ----------
    ImuSample s;
    imu_read(s);
    float acc_roll, acc_pitch;
    acc_to_angles_deg(s.ax_g, s.ay_g, s.az_g, acc_roll, acc_pitch);
    float roll  = kf_roll.update(s.gx_dps, acc_roll);
    float pitch = kf_pitch.update(s.gy_dps, acc_pitch);

    float az_earth = acc_earth_z_g(s.ax_g, s.ay_g, s.az_g, roll, pitch);
    if (xSemaphoreTake(mtx_baro, 0) == pdTRUE) { baro_m = shared_baro_m; xSemaphoreGive(mtx_baro); }
    kf_alt.update(baro_m, az_earth);          // predict + correct mỗi vòng, như bản gốc

    // ---------- 2. Lệnh từ tay điều khiển ----------
    rc_ok_prev = rc_ok;
    if (xSemaphoreTake(mtx_rc, 0) == pdTRUE) {
      rc_ok = shared_rc_ok;
      for (int i = 1; i <= 16; i++) ch[i] = shared_rc_ch[i];
      xSemaphoreGive(mtx_rc);
    }
    int sw_arm = switch_pos(ch[CH_ARM]), sw_mode = switch_pos(ch[CH_MODE]);

    // Lọc thông thấp lệnh cần gạt: y += a (x - y)
    const float a = STICK_FILTER_A;
    roll_sp     += a * ((ch[CH_ROLL]     - 1500) * (LIM_TILT_DEG / 500.0f)       - roll_sp);
    pitch_sp    += a * ((ch[CH_PITCH]    - 1500) * (LIM_TILT_DEG / 500.0f)       - pitch_sp);
    yaw_rate_sp += a * (-(ch[CH_YAW]     - 1500) * (LIM_YAW_RATE_DPS / 500.0f)   - yaw_rate_sp);
    climb_sp    += a * ((ch[CH_THROTTLE] - 1500) * (LIM_CLIMB_RATE_CMS / 500.0f) - climb_sp);

    // ---------- 3. Arm / disarm và chọn chế độ ----------
    if (rc_ok) {
      if (sw_arm != 2) {
        armed = false;
      } else if (arm_sw_prev != 2 && ch[CH_THROTTLE] < THROTTLE_ARM_MAX
                 && fabsf(roll) < 25.0f && fabsf(pitch) < 25.0f) {
        armed = true;     // vừa gạt lên nấc 2, ga ở đáy, drone không bị lật
      }
      arm_sw_prev = sw_arm;
      mode = (sw_mode == 2) ? MODE_ALT_HOLD : MODE_ANGLE;
    } else if (armed && baro_ok) {
      if (rc_ok_prev) failsafe_start_ms = millis();
      mode = MODE_FAILSAFE;                  // mất sóng khi đang bay: tự hạ
    } else {
      armed = false;                         // mất sóng mà không có baro: tắt máy
    }

    // Đã hạ xong khi mất sóng: ga ở đáy, hết tốc độ rơi, quá 2 giây -> tắt máy
    if (!rc_ok && armed && throttle <= ESC_MIN_ARMED
        && fabsf(kf_alt.vz_cms) < 5.0f && millis() - failsafe_start_ms > 2000) {
      armed = false;
    }

    if (!armed) pid_reset_all();

    // Chuyển từ ANGLE sang chế độ giữ độ cao khi đang bay: nạp sẵn khâu I của
    // PID độ cao bằng mức ga hiện tại để ga không tụt đột ngột (bumpless
    // transfer). Bản gốc không có bước này: khâu I bắt đầu từ 0.
    if (armed && mode_prev == MODE_ANGLE && mode != MODE_ANGLE) {
      pid_climb.integral = clampf((float)(throttle - ESC_IDLE), 0.0f, pid_climb.g.i_lim);
      pid_climb.prev_error = 0;
    }
    mode_prev = mode;

    // ---------- 4. Bộ điều khiển ----------
    // Ga: ANGLE lấy thẳng từ cần ga; ALT HOLD / FAILSAFE do PID tốc độ lên xuống
    float tilt_r = roll_sp, tilt_p = pitch_sp, yaw_sp = yaw_rate_sp;
    if (mode == MODE_ANGLE) {
      throttle = (int)(ch[CH_THROTTLE] * 0.8f);
      if (throttle < BLEED_BELOW) {          // ga ở đáy: xả dần khâu I
        pid_rate_roll.bleed(0.9f);  pid_rate_pitch.bleed(0.9f);  pid_rate_yaw.bleed(0.9f);
        pid_tilt_roll.bleed(0.9f);  pid_tilt_pitch.bleed(0.9f);
      }
    } else {
      float vz_sp = (mode == MODE_FAILSAFE) ? FAILSAFE_DESCENT_CMS : climb_sp;
      throttle = (int)(ESC_IDLE + pid_climb.step_climb(vz_sp, kf_alt.vz_cms));
      if (mode == MODE_FAILSAFE) { tilt_r = 0; tilt_p = 0; yaw_sp = 0; }
    }

    // PID xếp tầng: góc -> tốc độ góc mong muốn -> lệnh xoay
    float rate_r_sp = pid_tilt_roll.step(tilt_r, roll);
    float rate_p_sp = pid_tilt_pitch.step(tilt_p, pitch);
    float u_roll  = pid_rate_roll.step(rate_r_sp, s.gx_dps);
    float u_pitch = pid_rate_pitch.step(rate_p_sp, s.gy_dps);
    float u_yaw   = pid_rate_yaw.step(yaw_sp, s.gz_dps);

    // ---------- 5. Mixer và xuất ESC ----------
    MotorCmd out = armed ? mix_quad_x(throttle, u_roll, u_pitch, u_yaw, ESC_MIN_ARMED, ESC_MAX)
                         : MotorCmd{{ESC_IDLE, ESC_IDLE, ESC_IDLE, ESC_IDLE}};
    esc_write(out.m);

    // ---------- 6. Chụp lại cho debug (không bao giờ chờ mutex) ----------
    if (xSemaphoreTake(mtx_dbg, 0) == pdTRUE) {
      dbg.roll = roll;  dbg.pitch = pitch;  dbg.roll_sp = roll_sp;  dbg.pitch_sp = pitch_sp;
      dbg.alt_cm = kf_alt.z_cm;  dbg.vz_cms = kf_alt.vz_cms;  dbg.climb_sp = climb_sp;
      for (int i = 1; i <= 16; i++) dbg.ch[i] = ch[i];
      for (int i = 0; i < 4; i++) dbg.esc[i] = out.m[i];
      dbg.mode = mode;  dbg.armed = armed;  dbg.rc_ok = rc_ok;  dbg.loop_us = loop_us;
      xSemaphoreGive(mtx_dbg);
    }

    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
  }
}


// ============================================================================
//  rc_task - nhân 0, 500 Hz
// ============================================================================
void rc_task(void *) {
  int ch[17] = {0};
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    bool ok = sbus_update(ch);
    if (xSemaphoreTake(mtx_rc, 0) == pdTRUE) {
      shared_rc_ok = ok;
      for (int i = 1; i <= 16; i++) shared_rc_ch[i] = ch[i];
      xSemaphoreGive(mtx_rc);
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(RC_PERIOD_MS));
  }
}


// ============================================================================
//  baro_task - nhân 0, 100 Hz. Kiêm in debug (20 Hz) để vòng điều khiển
//  không bao giờ phải chờ Serial.
// ============================================================================
static void debug_print() {
#if defined(DEBUG_ATTITUDE) || defined(DEBUG_ALTITUDE) || defined(DEBUG_RC) || defined(DEBUG_LOOP)
  static int tick = 0;
  if (++tick % 5) return;
  if (xSemaphoreTake(mtx_dbg, 0) != pdTRUE) return;
  DebugSnap d = dbg;
  xSemaphoreGive(mtx_dbg);
  #ifdef DEBUG_ATTITUDE
    Serial.printf("%.1f,%.1f,%.1f,%.1f\n", d.roll_sp, d.roll, d.pitch_sp, d.pitch);
  #endif
  #ifdef DEBUG_ALTITUDE
    Serial.printf("%.1f,%.1f,%.1f\n", d.alt_cm, d.vz_cms, d.climb_sp);
  #endif
  #ifdef DEBUG_RC
    Serial.printf("r:%d p:%d t:%d y:%d arm:%d mode:%d | ok:%d armed:%d fm:%d esc:%d %d %d %d\n",
                  d.ch[1], d.ch[2], d.ch[3], d.ch[4], d.ch[5], d.ch[6],
                  d.rc_ok, d.armed, d.mode, d.esc[0], d.esc[1], d.esc[2], d.esc[3]);
  #endif
  #ifdef DEBUG_LOOP
    Serial.printf("loop_us:%u\n", d.loop_us);
  #endif
#endif
}

void baro_task(void *) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    float alt_m;
    if (baro_ok && baro_read(alt_m)) {
      if (xSemaphoreTake(mtx_baro, 0) == pdTRUE) { shared_baro_m = alt_m; xSemaphoreGive(mtx_baro); }
    }
    debug_print();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(BARO_PERIOD_MS));
  }
}


// ============================================================================
//  setup
// ============================================================================
static void halt_blink(const char *msg) {
  for (;;) { Serial.println(msg); digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(300); }
}

void setup() {
  Serial.begin(500000);
  pinMode(PIN_LED, OUTPUT);
  esc_begin();                                   // ESC nhận mức IDLE ngay từ đầu

#ifdef MOTOR_TEST
  // THÁO CÁNH! Mỗi motor quay nhẹ 1 giây theo thứ tự M1 -> M4, lặp mãi.
  Serial.println("MOTOR_TEST: M1 truoc phai, M2 sau trai, M3 truoc trai, M4 sau phai");
  delay(3000);
  for (;;) {
    for (int k = 0; k < 4; k++) {
      int m[4] = {ESC_IDLE, ESC_IDLE, ESC_IDLE, ESC_IDLE};
      m[k] = 900;
      Serial.printf("Dang quay M%d\n", k + 1);
      esc_write(m);  delay(1000);
      int idle[4] = {ESC_IDLE, ESC_IDLE, ESC_IDLE, ESC_IDLE};
      esc_write(idle);  delay(1000);
    }
  }
#endif

  if (!imu_begin()) halt_blink("KHONG TIM THAY ICM-20602 - khong cho bay");
#ifdef CALIBRATE_ACCEL
  imu_calibrate_accel();                         // không trả về
#endif
  imu_calibrate_gyro();

  baro_ok = baro_begin();
  Serial.printf("BMP388: %s\n", baro_ok ? "OK" : "KHONG CO (ALT HOLD va FAILSAFE se khong dung duoc)");

  sbus_begin();

  kf_roll.init(KF_ANGLE_SIGMA_RATE, KF_ANGLE_SIGMA_MEAS, CTRL_DT);
  kf_pitch.init(KF_ANGLE_SIGMA_RATE, KF_ANGLE_SIGMA_MEAS, CTRL_DT);
  kf_alt.init(KF_ALT_SIGMA_ACC, KF_ALT_SIGMA_BARO, CTRL_DT);
  pid_rate_roll.init({PID_RATE_RP}, CTRL_DT);
  pid_rate_pitch.init({PID_RATE_RP}, CTRL_DT);
  pid_rate_yaw.init({PID_RATE_YAW}, CTRL_DT);
  pid_tilt_roll.init({PID_TILT}, CTRL_DT);
  pid_tilt_pitch.init({PID_TILT}, CTRL_DT);
  pid_climb.init({PID_CLIMB}, CTRL_DT);

  mtx_rc = xSemaphoreCreateMutex();
  mtx_baro = xSemaphoreCreateMutex();
  mtx_dbg = xSemaphoreCreateMutex();
  if (!mtx_rc || !mtx_baro || !mtx_dbg) halt_blink("Loi tao mutex");

  Serial.println("LearnFC san sang");
  xTaskCreatePinnedToCore(rc_task,      "RC",   3072, NULL, 4, NULL, 0);
  xTaskCreatePinnedToCore(baro_task,    "BARO", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(control_task, "CTRL", 8192, NULL, 5, NULL, 1);
  vTaskDelete(NULL);                             // bỏ loopTask của Arduino
}

void loop() {}
