# Phần cứng và cách nối dây

## Danh sách linh kiện

Theo danh sách linh kiện đi kèm dự án ESP32_FC.

| Linh kiện | Loại | Vai trò |
|---|---|---|
| ESP32-WROOM-32, board 38 chân | vi điều khiển | chạy firmware LearnFC |
| Mạch đế VIREX (xem ảnh bên dưới) | mạch chuyển | gắn ESP32, ICM-20602, BMP388 và các cổng ESC, bộ thu |
| ICM-20602 | IMU | đo tốc độ góc và gia tốc |
| BMP388 | cảm biến áp suất | đo độ cao |
| Khung 5 inch | khung | |
| RS2205 2300KV × 4 | motor không chổi than | chạy pin 3S–4S |
| Cánh 5 inch × 2 cặp | cánh quạt | 2 cánh chiều thuận, 2 cánh chiều nghịch |
| GOKU G55M 4-in-1, BLHeli_32, 55 A | ESC | điều tốc 4 motor |
| Flywoo BEC 5 V/12 V 2 A | nguồn | hạ áp từ pin xuống 5 V cho mạch |
| LiPo 3S 2200 mAh 75C | pin | |
| Radiomaster RP3 ExpressLRS 2.4 GHz | bộ thu | nhận lệnh từ tay điều khiển |
| Radiomaster Pocket (ELRS 2.4 GHz) | tay điều khiển | |
| Đệm cao su chống rung M3 | phụ kiện | giảm rung truyền vào IMU |

> **Lưu ý về giao thức:** firmware LearnFC (giống bản level_1) đọc bộ thu bằng
> **SBUS** và xuất ESC bằng **PWM**. Bộ thu RP3 mặc định ra **CRSF**. Muốn dùng với
> LearnFC thì cần chỉnh RP3 xuất SBUS (một số phiên bản firmware ExpressLRS có tuỳ
> chọn này), hoặc viết thêm driver CRSF. ESC BLHeli_32 nhận được xung PWM. Hai điểm
> này **chưa được thử** trên phần cứng.

## Sơ đồ mạch

![Sơ đồ mạch VIREX v8](hinh/so-do-mach.jpg)

*Ảnh: sơ đồ "virex v8" đi kèm dự án ESP32_FC.* Mũi tên đỏ lớn là hướng mũi drone.
Trục X hướng về phía trước, trục Y hướng sang phải. Khung bên phải là vị trí và chiều
quay của 4 motor: vòng xanh dương (M1, M2) quay một chiều, vòng xanh lá (M3, M4) quay
chiều ngược lại.

## Bảng nối dây

| Thiết bị | Chân thiết bị | Chân ESP32 | Ghi chú |
|---|---|---|---|
| ICM-20602 | SCK | GPIO 18 | SPI, 10 MHz |
| | MISO (SDO) | GPIO 19 | |
| | MOSI (SDI) | GPIO 23 | |
| | CS | GPIO 5 | |
| BMP388 | SDA | GPIO 21 | I2C, 400 kHz |
| | SCL | GPIO 22 | |
| | SDO | GND | chọn địa chỉ 0x76 (nối lên 3.3 V thì là 0x77) |
| Bộ thu | tín hiệu SBUS | GPIO 35 | chân chỉ nhận vào; tín hiệu đảo, ESP32 tự đảo |
| ESC | M1 (trước phải) | GPIO 27 | |
| | M2 (sau trái) | GPIO 26 | |
| | M3 (trước trái) | GPIO 25 | |
| | M4 (sau phải) | GPIO 33 | |
| | GND tín hiệu | GND | ESC và ESP32 phải chung GND |
| LED báo | | GPIO 14 | xem lưu ý bên dưới |

Cấp nguồn: pin 3S → ESC 4-in-1 (cấp cho motor) và BEC → 5 V cho mạch đế. Các hàng
chân `GND 5V tín hiệu` trên mạch đế dùng để cắm ESC và bộ thu.

> **Cần kiểm tra:** code gốc và LearnFC dùng **GPIO 14** cho LED, nhưng trên mạch in
> của ảnh, cạnh LED lại ghi số **13**. Nếu LED không sáng lúc hiệu chỉnh gyro thì
> đổi `PIN_LED` trong `config.h` thành 13.

Các chân này đều khai báo ở `LearnFC/config.h`. Nếu nối khác thì chỉ cần sửa ở đó.

## Cài đặt Arduino IDE

1. Cài Arduino IDE 2.x.
2. Vào **File → Preferences → Additional boards manager URLs**, thêm:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. Vào **Boards Manager**, tìm `esp32` và cài gói **esp32 by Espressif Systems**.
   LearnFC chạy được với cả bản 2.x và 3.x. Bản gốc level_1 thì bắt buộc 2.0.17.
4. Chọn board **ESP32 Dev Module** (hoặc **ESP32-WROOM-DA Module** như hướng dẫn của
   bản gốc), chọn cổng COM.
5. Trên Windows, nếu không thấy cổng COM thì cài driver USB CP210x (đi kèm dự án
   ESP32_FC) hoặc CH340, tuỳ chip USB trên board.
6. Mở `LearnFC/LearnFC.ino`, bấm Upload. Serial Monitor đặt 500000 baud.

Trước khi lắp cánh, làm theo **các bước thử an toàn** trong [README.md](README.md).
