// ============================================================================
//  mixer.h - trộn ga và 3 lệnh xoay thành 4 lệnh motor cho khung quad X.
//  Xem notes/01-kien-truc-fc.md (sơ đồ motor).
//
//              TRƯỚC (mũi)
//        M3 ●             ● M1         M1, M2 quay cùng chiều
//             ╲         ╱              M3, M4 quay ngược lại
//                 ╳
//             ╱         ╲
//        M2 ●             ● M4
//                SAU
//
//  roll dương  = nghiêng phải -> tăng M2, M3 (bên trái), giảm M1, M4
//  pitch dương = chúi mũi    -> tăng M2, M4 (phía sau), giảm M1, M3
//  yaw dương   -> tăng M3, M4, giảm M1, M2 (lệch mômen phản lực của cánh)
//  Quy ước dấu giữ nguyên bản gốc; mô phỏng 3D đã kiểm tra đúng chiều.
// ============================================================================
#pragma once

struct MotorCmd { int m[4]; };

inline MotorCmd mix_quad_x(float throttle, float roll, float pitch, float yaw,
                           int lo, int hi) {
  float raw[4] = {
    throttle - roll - pitch - yaw,   // M1
    throttle + roll + pitch - yaw,   // M2
    throttle + roll - pitch + yaw,   // M3
    throttle - roll + pitch + yaw,   // M4
  };
  MotorCmd out;
  for (int i = 0; i < 4; i++) {
    int v = (int)raw[i];             // cắt phần thập phân như bản gốc (gán float -> int)
    out.m[i] = v < lo ? lo : (v > hi ? hi : v);
  }
  return out;
}
