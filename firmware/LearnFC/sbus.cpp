// ============================================================================
//  sbus.cpp - SBUS: 100 000 baud, 8E2, tín hiệu đảo (ESP32 đảo bằng phần cứng).
//
//  Khung 25 byte: 0x0F | 22 byte = 16 kênh x 11 bit | cờ | 0x00
//  Byte cờ:  bit 2 = mất khung (frame lost), bit 3 = failsafe của receiver.
//
//  Khác bản gốc: có xét bit failsafe. Nhiều receiver khi mất sóng vẫn tiếp tục
//  gửi khung đều đặn (giữ nguyên kênh cũ) và chỉ bật bit này. Nếu chỉ dựa vào
//  "lâu không thấy khung mới" như bản gốc thì sẽ không phát hiện được mất sóng.
// ============================================================================
#include "sbus.h"
#include "config.h"

#define FRAME_LEN      25
#define RAW_MIN       173
#define RAW_MAX      1811
#define OUT_MIN       990
#define OUT_MAX      2010
#define TIMEOUT_MS    200

static HardwareSerial uart(2);
static uint8_t  frame[FRAME_LEN];
static int      idx = -1;              // -1: đang chờ byte đầu khung
static uint8_t  prev_byte = 0xFF;
static uint32_t last_ok_ms = 0;
static int      ch_us[17];

void sbus_begin() {
  uart.begin(100000, SERIAL_8E2, PIN_SBUS_RX, -1, true);   // true = đảo tín hiệu
}

static void decode() {
  // 16 kênh 11 bit xếp liền nhau, bit thấp trước
  uint32_t acc = 0;
  int bits = 0, byte_i = 1;
  for (int c = 1; c <= 16; c++) {
    while (bits < 11) { acc |= (uint32_t)frame[byte_i++] << bits; bits += 8; }
    int raw = acc & 0x7FF;
    acc >>= 11;  bits -= 11;
    ch_us[c] = map(raw, RAW_MIN, RAW_MAX, OUT_MIN, OUT_MAX);
  }
}

bool sbus_update(int ch[17]) {
  while (uart.available()) {
    uint8_t b = uart.read();
    // Đầu khung: 0x0F đứng ngay sau byte kết thúc 0x00 của khung trước
    if (idx < 0) {
      if (b == 0x0F && prev_byte == 0x00) { frame[0] = b; idx = 1; }
    } else {
      frame[idx++] = b;
      if (idx == FRAME_LEN) {
        if (b == 0x00) {
          bool failsafe = frame[23] & (1 << 3);
          if (!failsafe) { decode(); last_ok_ms = millis(); }
        }
        idx = -1;
      }
    }
    prev_byte = b;
  }
  for (int i = 1; i <= 16; i++) ch[i] = ch_us[i];
  return last_ok_ms != 0 && (millis() - last_ok_ms) <= TIMEOUT_MS;
}
