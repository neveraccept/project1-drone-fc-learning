// ============================================================================
//  bmp388.cpp - driver BMP388 qua I2C 400 kHz.
//
//  Cấu hình giống bản gốc: ODR 50 Hz, OSR áp suất x8, nhiệt độ x1, IIR hệ số 3.
//  Thời gian đo theo datasheet mục 3.9.2:
//     t = 234 + (392 + 8*2020) + (163 + 1*2020) = 18 969 us  <  20 ms (50 Hz)
//
//  Công thức bù nhiệt và bù áp suất chép đúng phụ lục của datasheet Bosch
//  (bản số thực). Cao độ: h = 44330 (1 - (p / p0)^0.1903).
// ============================================================================
#include "bmp388.h"
#include "config.h"
#include <Wire.h>
#include <math.h>

#define REG_CHIP_ID   0x00
#define REG_ERR       0x02
#define REG_STATUS    0x03
#define REG_PWR_CTRL  0x1B
#define REG_OSR       0x1C
#define REG_ODR       0x1D
#define REG_CONFIG    0x1F
#define REG_CALIB     0x31
#define REG_CMD       0x7E
#define CHIP_ID       0x50

#define OSR_P_X8      0x03
#define OSR_T_X1      0x00
#define ODR_50HZ      0x02
#define IIR_COEF_3    0x02

static double t1, t2, t3, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11;
static float  alt_ref_m = 0;
static bool   ready = false;

static bool write_reg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(BARO_I2C_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// I2C đọc liền nhiều byte. Lưu ý: chỉ SPI mới có một byte rác sau địa chỉ,
// I2C thì dữ liệu thật tới ngay.
static bool read_regs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(BARO_I2C_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)BARO_I2C_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static inline uint16_t u16(const uint8_t *b) { return b[0] | (b[1] << 8); }
static inline int16_t  s16(const uint8_t *b) { return (int16_t)u16(b); }
static inline uint32_t u24(const uint8_t *b) { return b[0] | (b[1] << 8) | ((uint32_t)b[2] << 16); }

// 21 byte hệ số NVM_PAR_* bắt đầu từ 0x31, đổi sang số thực theo datasheet
static bool read_calibration() {
  uint8_t b[21];
  if (!read_regs(REG_CALIB, b, 21)) return false;
  t1  = u16(&b[0])  / pow(2, -8);
  t2  = u16(&b[2])  / pow(2, 30);
  t3  = (int8_t)b[4]  / pow(2, 48);
  p1  = (s16(&b[5]) - 16384) / pow(2, 20);
  p2  = (s16(&b[7]) - 16384) / pow(2, 29);
  p3  = (int8_t)b[9]  / pow(2, 32);
  p4  = (int8_t)b[10] / pow(2, 37);
  p5  = u16(&b[11]) / pow(2, -3);
  p6  = u16(&b[13]) / pow(2, 6);
  p7  = (int8_t)b[15] / pow(2, 8);
  p8  = (int8_t)b[16] / pow(2, 15);
  p9  = s16(&b[17]) / pow(2, 48);
  p10 = (int8_t)b[19] / pow(2, 48);
  p11 = (int8_t)b[20] / pow(2, 65);
  return true;
}

static double comp_temp(uint32_t raw) {
  double d1 = (double)raw - t1;
  return d1 * t2 + d1 * d1 * t3;
}

static double comp_press(uint32_t raw, double t) {
  double r = (double)raw;
  double out1 = p5 + p6 * t + p7 * t * t + p8 * t * t * t;
  double out2 = r * (p1 + p2 * t + p3 * t * t + p4 * t * t * t);
  double out3 = r * r * (p9 + p10 * t) + r * r * r * p11;
  return out1 + out2 + out3;
}

static double press_to_alt_m(double pa) {
  return 44330.0 * (1.0 - pow(pa / 101325.0, 0.1902949571836346));
}

// Đọc gộp STATUS (0x03) + DATA (0x04..0x09) trong một lần. Chỉ nhận khi cờ
// drdy_press bật, để không nạp trùng một mẫu hai lần vào bộ lọc.
static bool read_abs_alt(float &alt_abs_m) {
  uint8_t b[7];
  if (!read_regs(REG_STATUS, b, 7)) return false;
  if (!(b[0] & (1 << 5))) return false;
  uint32_t raw_p = u24(&b[1]), raw_t = u24(&b[4]);
  if (raw_p == 0 && raw_t == 0) return false;
  double t = comp_temp(raw_t);
  alt_abs_m = (float)press_to_alt_m(comp_press(raw_p, t));
  return true;
}

bool baro_begin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  delay(10);

  uint8_t id = 0;
  if (!read_regs(REG_CHIP_ID, &id, 1) || id != CHIP_ID) return false;

  write_reg(REG_CMD, 0xB6);                       // soft reset
  delay(10);
  if (!read_calibration()) return false;

  write_reg(REG_PWR_CTRL, 0x00);                  // sleep trước khi đổi cấu hình
  delay(2);
  write_reg(REG_OSR, (OSR_T_X1 << 3) | OSR_P_X8);
  write_reg(REG_ODR, ODR_50HZ);
  write_reg(REG_CONFIG, IIR_COEF_3 << 1);
  write_reg(REG_PWR_CTRL, 0x33);                  // bật áp suất + nhiệt, chế độ normal
  delay(5);

  uint8_t err = 0;
  if (!read_regs(REG_ERR, &err, 1) || (err & 0x07)) {
    Serial.printf("BMP388 loi cau hinh, ERR = 0x%02X\n", err);
    return false;
  }

  // Bỏ vài mẫu đầu cho bộ lọc IIR ổn định, rồi lấy trung bình 50 mẫu làm mốc 0
  float a;
  for (int i = 0; i < 10; ) { if (read_abs_alt(a)) i++; delay(5); }
  double sum = 0;
  for (int i = 0; i < 50; ) { if (read_abs_alt(a)) { sum += a; i++; } delay(5); }
  alt_ref_m = sum / 50.0;
  Serial.printf("BMP388: cao do goc %.2f m\n", alt_ref_m);
  ready = true;
  return true;
}

bool baro_read(float &alt_m) {
  if (!ready) return false;
  float a;
  if (!read_abs_alt(a)) return false;
  alt_m = a - alt_ref_m;
  return true;
}
