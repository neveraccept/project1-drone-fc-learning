// ============================================================================
//  sbus.h - giải mã SBUS. Xem notes/06-giao-tiep.md.
// ============================================================================
#pragma once
#include <Arduino.h>

void sbus_begin();
// Đọc hết byte đang chờ. Trả true khi còn sóng. ch[1..16] dải ~1000-2000.
bool sbus_update(int ch[17]);
