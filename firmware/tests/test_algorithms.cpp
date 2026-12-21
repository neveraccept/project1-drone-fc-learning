// Kiểm thử phần thuật toán của LearnFC trên máy tính (không cần ESP32).
// In ra kết quả để so với bản Python simulation/fc_algorithms.py,
// và tự kiểm tra bộ giải mã SBUS so với cách giải mã từng bit của bản gốc.
//
//   g++ -std=c++17 -O2 -I../LearnFC test_algorithms.cpp -o test && ./test
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cmath>
#include "attitude_kf.h"
#include "altitude_kf.h"
#include "pid.h"
#include "mixer.h"

// Chuỗi đầu vào tất định, giống hệt trong compare_with_python.py
static float input_a(int k) { return 30.0f * sinf(0.004f * k) + 3.0f * sinf(0.37f * k); }
static float input_b(int k) { return 10.0f * cosf(0.003f * k) + 2.0f * sinf(1.3f * k); }

int main() {
  const int N = 5000;
  AngleKalman kf;  kf.init(1.0f, 3.0f, 0.002f);
  AltitudeKalman alt;  alt.init(4.0f, 30.0f, 0.002f);
  Pid rate;  rate.init({0.5f, 1.4f, 0.03f, 200.0f, 400.0f}, 0.002f);
  Pid climb; climb.init({3.0f, 15.0f, 0.0f, 700.0f, 200.0f}, 0.002f);

  printf("k,angle,z,vz,u_rate,u_climb\n");
  for (int k = 0; k < N; k++) {
    float a = kf.update(input_a(k), input_b(k));
    alt.update(0.01f * input_b(k), 0.05f * sinf(0.01f * k));
    float u1 = rate.step(input_a(k), input_b(k));
    float u2 = climb.step_climb(input_b(k) * 5.0f, input_a(k));
    if (k % 50 == 0) printf("%d,%.6f,%.6f,%.6f,%.6f,%.6f\n", k, a, alt.z_cm, alt.vz_cms, u1, u2);
  }

  // ---- Mixer: kiểm tra chiều và kẹp ----
  MotorCmd m = mix_quad_x(1200, 50, 0, 0, 900, 1600);   // roll dương: M2, M3 tăng
  int fail = 0;
  if (!(m.m[1] > 1200 && m.m[2] > 1200 && m.m[0] < 1200 && m.m[3] < 1200)) fail++;
  m = mix_quad_x(1200, 0, 50, 0, 900, 1600);            // pitch dương: M2, M4 tăng
  if (!(m.m[1] > 1200 && m.m[3] > 1200 && m.m[0] < 1200 && m.m[2] < 1200)) fail++;
  m = mix_quad_x(1200, 0, 0, 50, 900, 1600);            // yaw dương: M3, M4 tăng
  if (!(m.m[2] > 1200 && m.m[3] > 1200 && m.m[0] < 1200 && m.m[1] < 1200)) fail++;
  m = mix_quad_x(1590, 400, 400, 0, 900, 1600);         // kẹp hai đầu
  for (int i = 0; i < 4; i++) if (m.m[i] < 900 || m.m[i] > 1600) fail++;

  // ---- SBUS: giải mã kiểu tích luỹ bit (LearnFC) so với từng bit (bản gốc) ----
  srand(1);
  for (int t = 0; t < 1000; t++) {
    uint8_t f[25];
    for (int i = 0; i < 25; i++) f[i] = rand() & 0xFF;
    int a1[17], a2[17];
    { int bit_ptr = 0, byte_ptr = 1;                     // cách của bản gốc
      for (int c = 1; c <= 16; c++) { a1[c] = 0;
        for (int b = 0; b < 11; b++) { a1[c] |= ((f[byte_ptr] >> bit_ptr) & 1) << b;
          if (++bit_ptr > 7) { bit_ptr = 0; byte_ptr++; } } } }
    { uint32_t acc = 0; int bits = 0, bi = 1;           // cách của LearnFC (sbus.cpp)
      for (int c = 1; c <= 16; c++) {
        while (bits < 11) { acc |= (uint32_t)f[bi++] << bits; bits += 8; }
        a2[c] = acc & 0x7FF; acc >>= 11; bits -= 11; } }
    for (int c = 1; c <= 16; c++) if (a1[c] != a2[c]) { fail++; break; }
  }

  fprintf(stderr, "mixer + sbus: %s (%d loi)\n", fail ? "FAIL" : "OK", fail);
  return fail ? 1 : 0;
}
