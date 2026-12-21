// ============================================================================
//  icm20602.cpp - driver ICM-20602 qua SPI 10 MHz.
//
//  Khác bản gốc ở cách đọc dữ liệu: đọc LIỀN 14 byte từ 0x3B (gia tốc 6 byte,
//  nhiệt độ 2 byte, gyro 6 byte) vào một mảng rồi mới ghép byte.
//    - Gia tốc và gyro thuộc cùng một thời điểm lấy mẫu.
//    - Tránh viết  x = (SPI.transfer(0) << 8) | SPI.transfer(0);  vì C++ không
//      quy định vế nào được tính trước, nên byte cao/thấp có thể bị đảo tuỳ
//      trình biên dịch.
// ============================================================================
#include "icm20602.h"
#include "config.h"
#include <SPI.h>

#define REG_CONFIG         0x1A
#define REG_GYRO_CONFIG    0x1B
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_CONFIG2  0x1D
#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_WHO_AM_I       0x75
#define WHO_AM_I_VALUE     0x12

#define GYRO_LSB_PER_DPS   16.4f      // thang ±2000 dps (FS_SEL = 3)
#define ACC_LSB_PER_G      2048.0f    // thang ±16 g     (AFS_SEL = 3)

static SPISettings spi_cfg(10000000, MSBFIRST, SPI_MODE0);
static float bias_gx = 0, bias_gy = 0, bias_gz = 0;

static void write_reg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(spi_cfg);
  digitalWrite(PIN_IMU_CS, LOW);
  SPI.transfer(reg & 0x7F);            // bit 7 = 0: ghi
  SPI.transfer(val);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.endTransaction();
}

static void read_regs(uint8_t reg, uint8_t *buf, size_t len) {
  SPI.beginTransaction(spi_cfg);
  digitalWrite(PIN_IMU_CS, LOW);
  SPI.transfer(reg | 0x80);            // bit 7 = 1: đọc
  for (size_t i = 0; i < len; i++) buf[i] = SPI.transfer(0x00);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.endTransaction();
}

static inline int16_t be16(const uint8_t *b) { return (int16_t)((b[0] << 8) | b[1]); }

// Đọc thô: gia tốc (g) và gyro (độ/s), CHƯA bù lệch
static void read_raw(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  uint8_t b[14];
  read_regs(REG_ACCEL_XOUT_H, b, 14);
  ax = be16(&b[0])  / ACC_LSB_PER_G;
  ay = be16(&b[2])  / ACC_LSB_PER_G;
  az = be16(&b[4])  / ACC_LSB_PER_G;
  // b[6], b[7] là nhiệt độ, không dùng
  gx = be16(&b[8])  / GYRO_LSB_PER_DPS;
  gy = be16(&b[10]) / GYRO_LSB_PER_DPS;
  gz = be16(&b[12]) / GYRO_LSB_PER_DPS;
}

bool imu_begin() {
  pinMode(PIN_IMU_CS, OUTPUT);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.begin();
  delay(10);

  uint8_t id = 0;
  read_regs(REG_WHO_AM_I, &id, 1);
  if (id != WHO_AM_I_VALUE) return false;

  // Thoát ngủ, CLKSEL = 001. Datasheet mục PWR_MGMT_1: "It is required that
  // CLKSEL[2:0] be set to 001 to achieve full gyroscope performance".
  // (Bản gốc ghi 0x00, tức dùng dao động nội 20 MHz.)
  write_reg(REG_PWR_MGMT_1, 0x01);
  delay(50);
  write_reg(REG_GYRO_CONFIG,   0x18);  // ±2000 dps
  write_reg(REG_ACCEL_CONFIG,  0x18);  // ±16 g
  write_reg(REG_CONFIG,        IMU_DLPF_GYRO);
  write_reg(REG_ACCEL_CONFIG2, IMU_DLPF_ACC);
  delay(50);
  return true;
}

// Đo 500 mẫu, lặp lại tới khi hai đợt liên tiếp gần như bằng nhau, tức là
// drone đã thật sự đứng yên. Ngưỡng 0.08 dps giống bản gốc (tổng 40 / 500 mẫu).
void imu_calibrate_gyro() {
  const int N = 500;
  const float STABLE_DPS = 0.08f;
  float prev[3] = {1e9f, 1e9f, 1e9f};
  for (;;) {
    double sum[3] = {0, 0, 0};
    digitalWrite(PIN_LED, HIGH);
    for (int i = 0; i < N; i++) {
      float ax, ay, az, gx, gy, gz;
      read_raw(ax, ay, az, gx, gy, gz);
      sum[0] += gx;  sum[1] += gy;  sum[2] += gz;
      delayMicroseconds(500);
    }
    float mean[3] = {(float)(sum[0] / N), (float)(sum[1] / N), (float)(sum[2] / N)};
    bool stable = true;
    for (int k = 0; k < 3; k++) {
      if (fabsf(mean[k] - prev[k]) > STABLE_DPS) stable = false;
      prev[k] = mean[k];
    }
    digitalWrite(PIN_LED, LOW);
    if (stable) break;
    Serial.println("Gyro: dang hieu chinh, giu drone dung yen...");
  }
  bias_gx = prev[0];  bias_gy = prev[1];  bias_gz = prev[2];
  Serial.printf("Gyro bias (dps): %.3f %.3f %.3f\n", bias_gx, bias_gy, bias_gz);
}

bool imu_read(ImuSample &s) {
  float ax, ay, az, gx, gy, gz;
  read_raw(ax, ay, az, gx, gy, gz);
  s.ax_g = ax + ACC_OFFSET_X_G;
  s.ay_g = ay + ACC_OFFSET_Y_G;
  s.az_g = az + ACC_OFFSET_Z_G;
  s.gx_dps = gx - bias_gx;
  s.gy_dps = gy - bias_gy;
  s.gz_dps = gz - bias_gz;
  // Cả 6 trục đều bằng 0 thường là mất kết nối SPI
  return !(ax == 0 && ay == 0 && az == 0 && gx == 0 && gy == 0 && gz == 0);
}

// Đặt drone nằm phẳng: đúng ra phải đọc X = 0, Y = 0, Z = +1 g.
// Đo trung bình 2000 mẫu, in ra ba dòng #define để dán vào config.h rồi dừng.
void imu_calibrate_accel() {
  Serial.println("\n=== HIEU CHINH GIA TOC KE: dat drone nam phang, khong cham vao ===");
  for (int s = 5; s > 0; s--) { Serial.printf("Bat dau sau %d s\n", s); delay(1000); }
  double sx = 0, sy = 0, sz = 0;
  const int N = 2000;
  for (int i = 0; i < N; i++) {
    float ax, ay, az, gx, gy, gz;
    read_raw(ax, ay, az, gx, gy, gz);
    sx += ax;  sy += ay;  sz += az;
    delay(2);
  }
  float mx = sx / N, my = sy / N, mz = sz / N;
  Serial.printf("Do duoc: X=%+.4f Y=%+.4f Z=%+.4f (g)\n", mx, my, mz);
  if (mz < 0.8f || fabsf(mx) > 0.3f || fabsf(my) > 0.3f) {
    Serial.println("Tu the khong dung (Z phai gan +1, X/Y gan 0). Dat lai roi reset.");
  } else {
    Serial.println("Dan 3 dong sau vao config.h, roi tat CALIBRATE_ACCEL:");
    Serial.printf("#define ACC_OFFSET_X_G  %+.4ff\n", -mx);
    Serial.printf("#define ACC_OFFSET_Y_G  %+.4ff\n", -my);
    Serial.printf("#define ACC_OFFSET_Z_G  %+.4ff\n", 1.0f - mz);
  }
  for (;;) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(500); }
}
