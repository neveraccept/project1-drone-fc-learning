// ============================================================================
//  esc_pwm.h - xuất PWM cho 4 ESC bằng LEDC. Xem notes/06-giao-tiep.md.
//  391 Hz, 11 bit: 1 đơn vị = 1/(391*2048) s ~ 1.249 us, nên 800 ~ 1000 us,
//  1600 ~ 2000 us.
// ============================================================================
#pragma once
#include <Arduino.h>

void esc_begin();
void esc_write(const int m[4]);
