// ============================================================================
//  bmp388.h - driver BMP388 qua I2C, không dùng thư viện ngoài.
//  Xem notes/03-bmp388.md.
// ============================================================================
#pragma once
#include <Arduino.h>

bool  baro_begin();              // dò chip, đọc hệ số hiệu chỉnh, cấu hình, đo mốc 0
bool  baro_read(float &alt_m);   // true khi có mẫu MỚI; alt_m = cao hơn điểm khởi động
