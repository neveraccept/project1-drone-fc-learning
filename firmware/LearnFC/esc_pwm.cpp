#include "esc_pwm.h"
#include "config.h"

#define ESC_FREQ_HZ  391
#define ESC_BITS      11

static const int pins[4] = {PIN_ESC_1, PIN_ESC_2, PIN_ESC_3, PIN_ESC_4};

void esc_begin() {
  for (int i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(pins[i], ESC_FREQ_HZ, ESC_BITS);          // API của core 3.x
#else
    ledcSetup(i, ESC_FREQ_HZ, ESC_BITS);                 // API của core 2.x
    ledcAttachPin(pins[i], i);
#endif
  }
  const int idle[4] = {ESC_IDLE, ESC_IDLE, ESC_IDLE, ESC_IDLE};
  esc_write(idle);
}

void esc_write(const int m[4]) {
  for (int i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pins[i], m[i]);
#else
    ledcWrite(i, m[i]);
#endif
  }
}
