// ============================================================================
//  pid.h - PID rời rạc. Xem notes/05-pid.md.
//
//     e_k = setpoint - đo được
//     P   = Kp e_k
//     I_k = kẹp( I_{k-1} + Ki (e_k + e_{k-1}) dt / 2 )   tích phân hình thang
//     D   = Kd (e_k - e_{k-1}) / dt                       sai phân lùi
//     u   = kẹp( P + I + D )
// ============================================================================
#pragma once

struct PidGains { float kp, ki, kd, i_lim, out_lim; };

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

struct Pid {
  PidGains g{};
  float integral = 0.0f, prev_error = 0.0f, dt = 0.002f;

  void init(PidGains gains, float dt_s) { g = gains; dt = dt_s; reset(); }
  void reset() { integral = 0.0f; prev_error = 0.0f; }
  void bleed(float factor) { integral *= factor; }

  // PID thường: khâu I và đầu ra đều kẹp đối xứng
  float step(float setpoint, float measured) {
    float e = setpoint - measured;
    float p = g.kp * e;
    integral = clampf(integral + g.ki * (e + prev_error) * dt * 0.5f, -g.i_lim, g.i_lim);
    float d = g.kd * (e - prev_error) / dt;
    prev_error = e;
    return clampf(p + integral + d, -g.out_lim, g.out_lim);
  }

  // PID trục thẳng đứng: out_lim dùng để kẹp RIÊNG khâu P; khâu I nằm trong
  // [0, i_lim] vì nó gánh phần ga treo máy, không bao giờ cần âm.
  float step_climb(float setpoint, float measured) {
    float e = setpoint - measured;
    float p = clampf(g.kp * e, -g.out_lim, g.out_lim);
    integral = clampf(integral + g.ki * (e + prev_error) * dt * 0.5f, 0.0f, g.i_lim);
    float d = g.kd * (e - prev_error) / dt;
    prev_error = e;
    return p + integral + d;
  }
};
