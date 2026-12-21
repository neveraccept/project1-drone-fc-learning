// ============================================================================
//  icm20602.h - driver ICM-20602 qua SPI. Xem notes/02-icm20602.md.
// ============================================================================
#pragma once
#include <Arduino.h>

struct ImuSample {
  float ax_g, ay_g, az_g;              // gia tốc, đã bù lệch
  float gx_dps, gy_dps, gz_dps;        // tốc độ góc, đã trừ bias gyro
};

bool imu_begin();                      // mở SPI, kiểm tra WHO_AM_I, cấu hình
void imu_calibrate_gyro();             // đứng yên tới khi đo được bias ổn định
void imu_calibrate_accel();            // chỉ dùng khi bật CALIBRATE_ACCEL; không trả về
bool imu_read(ImuSample &s);           // đọc một mẫu, trả false nếu lỗi
