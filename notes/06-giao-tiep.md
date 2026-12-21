# 06. Giao thức truyền thông

## Giao tiếp với cảm biến

| | SPI (ICM-20602) | I2C (BMP388) |
|---|---|---|
| Số dây | 4: SCK, MOSI, MISO, CS | 2: SDA, SCL |
| Tốc độ trong firmware | 10 MHz | 400 kHz (đặt bằng `Wire.setClock(400000)`; mặc định của Wire là 100 kHz) |
| Chọn thiết bị | chân CS riêng cho từng thiết bị | địa chỉ 7 bit (0x76 hoặc 0x77) |
| Song công | toàn song công | bán song công |
| Phù hợp với | dữ liệu nhanh: IMU đọc ở 500 Hz | dữ liệu chậm: baro ở 50 Hz |

Với ICM-20602, bit 7 của byte địa chỉ quy định chiều: 1 là đọc, 0 là ghi. Với
BMP388 qua I2C, firmware dùng *repeated start* (`endTransmission(false)`) giữa lúc
ghi địa chỉ thanh ghi và lúc đọc.

## Tay điều khiển → bộ thu → FC

**SBUS** (bản level_1): UART 100000 baud, 8E2, **tín hiệu đảo**. ESP32 đảo được bằng
phần cứng UART nên không cần mạch đảo bên ngoài. Mỗi khung dài 25 byte: `0x0F`, 22
byte chứa 16 kênh × 11 bit, 1 byte cờ, rồi byte kết thúc `0x00`. Giá trị thô 173–1811
được quy đổi ra dải 990–2010 (xấp xỉ 1000–2000). Nếu quá 200 ms không có khung mới thì coi là mất sóng.

**CRSF** (bộ thu RP3 ExpressLRS mình có): UART 420000 baud, không đảo, khung có độ
dài thay đổi và có **CRC8**. CRSF hai chiều nên gửi được telemetry (điện áp pin...)
ngược về tay điều khiển.

## FC → ESC

**PWM** (bản level_1): xung 1000–2000 µs, lặp ở tần số 391 Hz, tạo bằng bộ LEDC của
ESP32 với độ phân giải 11 bit. Cách này đơn giản nhưng cần hiệu chỉnh dải ga cho ESC,
và độ phân giải bị giới hạn.

**DShot** (ESC GOKU G55M mình có): giao thức số. Mỗi khung 16 bit gồm 11 bit ga
(0–2047), 1 bit yêu cầu telemetry và 4 bit CRC. DShot600 truyền 600 kbit/s, mỗi khung
khoảng 27 µs. DShot không cần hiệu chỉnh dải ga và chống nhiễu tốt hơn PWM. Trên
ESP32, DShot thường được tạo bằng ngoại vi **RMT**.

## Áp dụng vào bộ linh kiện của dự án

Bộ thu RP3 và ESC GOKU G55M trong danh sách linh kiện dùng **CRSF** và **DShot**,
còn firmware level_1 và LearnFC dùng **SBUS** và **PWM**. Phần thuật toán (IMU,
Kalman, PID, mixer) không phụ thuộc vào giao thức, nên có hai cách:

- Giữ nguyên firmware: chỉnh bộ thu xuất SBUS và cho ESC nhận PWM.
- Viết thêm driver CRSF (đọc bộ thu) và DShot (xuất ESC). Khi đó chỉ thay hai file
  `sbus.cpp` và `esc_pwm.cpp` trong LearnFC, phần còn lại giữ nguyên.

Cả hai cách đều chưa được thử trên phần cứng.
