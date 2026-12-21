// ============================================================================
//  attitude_kf.h - Kalman 1 chiều ước lượng một góc nghiêng (roll hoặc pitch).
//  Không phụ thuộc Arduino, nên biên dịch và kiểm thử được trên máy tính.
//
//  Trạng thái x = góc (độ). Đầu vào u = tốc độ góc từ gyro (độ/s).
//  Phép đo z = góc tính từ gia tốc kế (độ).  Xem notes/04-kalman.md.
//
//     Dự đoán:   x- = x + dt*u          P- = P + (dt*sigma_rate)^2
//     Hiệu chỉnh: K = P- / (P- + sigma_meas^2)
//                 x  = x- + K (z - x-)   P  = (1 - K) P-
// ============================================================================
#pragma once
#include <math.h>

struct AngleKalman {
  float angle_deg = 0.0f;
  float var       = 2.0f * 2.0f;   // độ bất định ban đầu, như bản gốc
  float q         = 0.0f;          // (dt*sigma_rate)^2
  float r         = 0.0f;          // sigma_meas^2
  float dt        = 0.0f;

  void init(float sigma_rate_dps, float sigma_meas_deg, float dt_s) {
    dt = dt_s;
    q  = (dt_s * sigma_rate_dps) * (dt_s * sigma_rate_dps);
    r  = sigma_meas_deg * sigma_meas_deg;
  }

  float update(float rate_dps, float meas_deg) {
    angle_deg += dt * rate_dps;                 // 1. dự đoán
    var       += q;
    float k = var / (var + r);                  // 2. hiệu chỉnh
    angle_deg += k * (meas_deg - angle_deg);
    var        = (1.0f - k) * var;
    return angle_deg;
  }
};

// Góc roll/pitch suy ra từ riêng gia tốc kế (đơn vị g). Xem notes/02-icm20602.md.
inline void acc_to_angles_deg(float ax, float ay, float az,
                              float &roll_deg, float &pitch_deg) {
  const float R2D = 57.29577951f;
  roll_deg  =  atanf(ay / sqrtf(ax * ax + az * az)) * R2D;
  pitch_deg = -atanf(ax / sqrtf(ay * ay + az * az)) * R2D;
}

// Chiếu gia tốc thân máy lên trục thẳng đứng của mặt đất rồi trừ 1 g.
inline float acc_earth_z_g(float ax, float ay, float az,
                           float roll_deg, float pitch_deg) {
  const float D2R = 0.01745329252f;
  float sr = sinf(roll_deg * D2R),  cr = cosf(roll_deg * D2R);
  float sp = sinf(pitch_deg * D2R), cp = cosf(pitch_deg * D2R);
  return -sp * ax + cp * sr * ay + cp * cr * az - 1.0f;
}
