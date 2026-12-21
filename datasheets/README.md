# Datasheet

Datasheet của vi điều khiển và cảm biến dùng trong dự án. Các số liệu về cảm biến
trong `notes/`, `simulation/` và `firmware/` đều lấy từ các tài liệu này.

| Linh kiện | Chức năng | File | Hãng, phiên bản | Dùng ở |
|---|---|---|---|---|
| ESP32 | vi điều khiển của bộ điều khiển bay (2 nhân Xtensa LX6, 240 MHz) | [ESP32_series_datasheet_v5.3.pdf](ESP32_series_datasheet_v5.3.pdf) | Espressif, ESP32 Series Datasheet v5.3 | `notes/01-kien-truc-fc.md`, toàn bộ `firmware/` |
| ESP32-WROOM-32 | module chứa chip ESP32 trên mạch bay | [ESP32-WROOM-32_datasheet_v3.8.pdf](ESP32-WROOM-32_datasheet_v3.8.pdf) | Espressif, v3.8 | sơ đồ chân, cấp nguồn |
| ICM-20602 | IMU 6 trục (gyro + gia tốc kế), SPI | [ICM-20602_datasheet_DS-000176_v1.1.pdf](ICM-20602_datasheet_DS-000176_v1.1.pdf) | TDK InvenSense, DS-000176 v1.1 | `notes/02-icm20602.md`, `firmware/LearnFC/icm20602.cpp` |
| BMP388 | cảm biến áp suất (đo độ cao), I2C | [BMP388_datasheet_BST-BMP388-DS001.pdf](BMP388_datasheet_BST-BMP388-DS001.pdf) | Bosch Sensortec, BST-BMP388-DS001 rev 1.7 | `notes/03-bmp388.md`, `firmware/LearnFC/bmp388.cpp` |
| Arduino UNO Q | board cho hướng AI ở Project 2 (Qualcomm QRB2210 chạy Linux + STM32U585) | [Arduino_UNO_Q_datasheet_ABX00162-ABX00173.pdf](Arduino_UNO_Q_datasheet_ABX00162-ABX00173.pdf) | Arduino, SKU ABX00162 / ABX00173 | `uno-q/README.md` |

Các mục hay tra cứu:

- **ICM-20602:** bảng thanh ghi (PWR_MGMT_1, CONFIG, GYRO_CONFIG, ACCEL_CONFIG,
  ACCEL_CONFIG2), bảng DLPF của gyro và gia tốc kế, thông số nhiễu, WHO_AM_I = 0x12.
- **ESP32:** sơ đồ chân và chức năng GPIO (chân chỉ vào như GPIO35 dùng cho SBUS),
  bộ LEDC (PWM cho ESC), SPI, I2C, UART.
- **BMP388:** mục 3.9.2 (thời gian đo theo OSR), Bảng 8 (nhiễu theo hệ số IIR), bảng
  thanh ghi, phụ lục công thức bù nhiệt và bù áp suất bằng số thực.

Bản quyền của datasheet thuộc về các hãng sản xuất (Espressif, Arduino, TDK InvenSense,
Bosch Sensortec). Các file này chỉ được để ở đây cho tiện tra cứu.
