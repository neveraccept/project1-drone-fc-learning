// ============================================================================
//  altitude_kf.h - Kalman 2 trạng thái ước lượng độ cao và tốc độ lên xuống.
//  Xem notes/04-kalman.md, phần Kalman độ cao.
//
//     trạng thái  x = [z (cm), vz (cm/s)]'
//     đầu vào     u = gia tốc thẳng đứng (cm/s^2)
//     phép đo     m = độ cao baro (cm)
//
//     F = [1 dt; 0 1]   G = [dt^2/2; dt]   Q = G G' sigma_acc^2
//     H = [1 0]         R = sigma_baro^2
//
//  Bản gốc dùng thư viện BasicLinearAlgebra. Ở đây ma trận chỉ 2x2 và phép
//  đo là một số, nên mình khai triển tay từng phần tử: bỏ được thư viện ngoài
//  mà kết quả giống hệt (đã kiểm tra bằng tests/test_algorithms.cpp).
//
//  Giữ cách làm của bản gốc: gọi predict + correct MỖI vòng 500 Hz, kể cả khi
//  baro chưa có mẫu mới. Với sigma_acc = 4 thì K rất nhỏ, chỉ đủ kéo về baro
//  khi được áp dụng 500 lần mỗi giây (mô phỏng 2 đã kiểm chứng điều này).
// ============================================================================
#pragma once

struct AltitudeKalman {
  float z_cm = 0.0f, vz_cms = 0.0f;
  float p00 = 0, p01 = 0, p10 = 0, p11 = 0;   // ma trận P
  float q00 = 0, q01 = 0, q11 = 0;            // ma trận Q (đối xứng)
  float r = 0, dt = 0;

  void init(float sigma_acc_cms2, float sigma_baro_cm, float dt_s) {
    dt = dt_s;
    float g0 = 0.5f * dt_s * dt_s, g1 = dt_s, s2 = sigma_acc_cms2 * sigma_acc_cms2;
    q00 = g0 * g0 * s2;  q01 = g0 * g1 * s2;  q11 = g1 * g1 * s2;
    r = sigma_baro_cm * sigma_baro_cm;
    z_cm = vz_cms = 0;
    p00 = p01 = p10 = p11 = 0;
  }

  // acc_g: gia tốc thẳng đứng đã trừ trọng lực, đơn vị g
  void predict(float acc_g) {
    float a = acc_g * 981.0f;                       // g -> cm/s^2
    z_cm   += dt * vz_cms + 0.5f * dt * dt * a;     // x = F x + G u
    vz_cms += dt * a;
    float n00 = p00 + dt * (p10 + p01) + dt * dt * p11;   // P = F P F' + Q
    float n01 = p01 + dt * p11;
    float n10 = p10 + dt * p11;
    p00 = n00 + q00;  p01 = n01 + q01;  p10 = n10 + q01;  p11 = p11 + q11;
  }

  void correct(float baro_m) {
    float l = p00 + r;                              // L = H P H' + R
    if (l < 1e-6f) return;
    float k0 = p00 / l, k1 = p10 / l;               // K = P H' / L
    float innov = baro_m * 100.0f - z_cm;           // m -> cm
    z_cm   += k0 * innov;
    vz_cms += k1 * innov;
    float n00 = (1 - k0) * p00, n01 = (1 - k0) * p01;   // P = (I - K H) P
    float n10 = p10 - k1 * p00, n11 = p11 - k1 * p01;
    p00 = n00;  p01 = n01;  p10 = n10;  p11 = n11;
  }

  void update(float baro_m, float acc_g) { predict(acc_g); correct(baro_m); }
};
