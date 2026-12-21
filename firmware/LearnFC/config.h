// ============================================================================
//  config.h - mọi thông số cần chỉnh đều nằm ở file này.
//
//  Phần cứng, chân pin, hệ số PID và giới hạn giữ ĐÚNG như firmware gốc,
//  vì đó là bộ số đã bay được trên khung này. Bản này chưa bay thử.
// ============================================================================
#pragma once

// ---- Nhịp vòng lặp ----------------------------------------------------------
#define CTRL_PERIOD_MS     2          // vòng điều khiển 500 Hz
#define CTRL_DT            0.002f     // giây
#define RC_PERIOD_MS       2          // đọc SBUS 500 Hz
#define BARO_PERIOD_MS     10         // đọc BMP388 100 Hz (cảm biến ra mẫu 50 Hz)

// ---- Chân kết nối (sơ đồ virex v8) -----------------------------------------
//   M3 (trước trái, GPIO25)    M1 (trước phải, GPIO27)
//   M2 (sau trái,  GPIO26)     M4 (sau phải,   GPIO33)
#define PIN_ESC_1          27
#define PIN_ESC_2          26
#define PIN_ESC_3          25
#define PIN_ESC_4          33

#define PIN_IMU_CS          5         // ICM-20602, SPI mặc định (SCK 18, MISO 19, MOSI 23)
#define PIN_LED            14
#define PIN_SBUS_RX        35         // UART2, SBUS là tín hiệu đảo
#define PIN_I2C_SDA        21
#define PIN_I2C_SCL        22
#define BARO_I2C_ADDR    0x76

// ---- Kênh tay điều khiển ----------------------------------------------------
#define CH_ROLL             1
#define CH_PITCH            2
#define CH_THROTTLE         3
#define CH_YAW              4
#define CH_ARM              5         // nấc trên cùng = arm
#define CH_MODE             6         // nấc 0, 1 = ANGLE; nấc 2 = ALT HOLD

// ---- Giới hạn lệnh từ cần gạt ----------------------------------------------
#define LIM_TILT_DEG          20.0f
#define LIM_YAW_RATE_DPS     100.0f
#define LIM_CLIMB_RATE_CMS   100.0f
#define FAILSAFE_DESCENT_CMS -60.0f
#define STICK_FILTER_A        0.05f   // lọc mượt cần gạt, tau ~ 38 ms ở 500 Hz

// ---- Xung ESC (đơn vị của LEDC 11 bit ở 391 Hz, 800 ~ 1000 us) -------------
#define ESC_IDLE          800
#define ESC_MIN_ARMED     900
#define ESC_MAX          1600
#define THROTTLE_ARM_MAX 1050         // chỉ cho arm khi cần ga dưới mức này
#define BLEED_BELOW       830         // ga dưới mức này thì xả dần khâu I

// ---- Hệ số PID (giữ nguyên bản gốc) ----------------------------------------
//                       Kp      Ki      Kd     giới hạn I   giới hạn ra
#define PID_RATE_RP      0.5f,   1.4f,   0.03f, 200.0f,      400.0f
#define PID_RATE_YAW     1.0f,  10.0f,   0.0f,  100.0f,      100.0f
#define PID_TILT        10.0f,   0.0f,   0.0f,  200.0f,      400.0f
//                       Kp      Ki      Kd     trần I       chặn P
#define PID_CLIMB        3.0f,  15.0f,   0.0f,  700.0f,      200.0f

// ---- Bộ lọc Kalman ----------------------------------------------------------
#define KF_ANGLE_SIGMA_RATE   1.0f    // độ/s, độ bất định của gyro
#define KF_ANGLE_SIGMA_MEAS   3.0f    // độ, độ bất định góc từ gia tốc kế
#define KF_ALT_SIGMA_ACC      4.0f    // cm/s^2
#define KF_ALT_SIGMA_BARO    30.0f    // cm

// ---- ICM-20602 --------------------------------------------------------------
// Bộ lọc thông thấp trong chip. Theo datasheet (bảng thanh ghi CONFIG):
//   gyro: 0x05 = 10.2 Hz, 0x06 = 5.1 Hz, 0x07 = 3281 Hz (KHÔNG phải 2.5 Hz)
//   acc : 0x05 = 10.2 Hz, 0x06 = 5.1 Hz
#define IMU_DLPF_GYRO    0x06
#define IMU_DLPF_ACC     0x05

// Bù lệch gia tốc kế (g). Đo bằng cách bật CALIBRATE_ACCEL bên dưới.
#define ACC_OFFSET_X_G   0.00f
#define ACC_OFFSET_Y_G   0.00f
#define ACC_OFFSET_Z_G   0.00f

// ---- Chế độ đặc biệt (mỗi lần chỉ bật MỘT) ---------------------------------
// #define CALIBRATE_ACCEL   // đo bù lệch gia tốc kế rồi dừng, không cho bay
// #define MOTOR_TEST        // THÁO CÁNH: quay lần lượt M1..M4 để kiểm tra chân
// #define DEBUG_ATTITUDE    // in góc ước lượng và góc mong muốn
// #define DEBUG_ALTITUDE    // in độ cao, tốc độ lên xuống
// #define DEBUG_RC          // in các kênh tay điều khiển
// #define DEBUG_LOOP        // in chu kì vòng điều khiển (phải ~2000 us)
