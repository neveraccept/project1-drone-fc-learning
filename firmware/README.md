# Firmware LearnFC

Đây là firmware bay cho ESP32 mà mình **tự viết lại** sau khi tìm hiểu firmware
`KyThuatUAV_FC_level_1` qua các notes và mô phỏng trong repo này. Mục tiêu là
chứng minh mình hiểu từng khối, nên mỗi file đều trỏ ngược về note giải thích nó.

> **Chưa bay thử.** Code mới được kiểm tra trên máy tính (xem mục Kiểm thử).
> Lần đầu nạp vào mạch: **tháo cánh**, chạy `MOTOR_TEST` và các chế độ DEBUG trước.

## Ghi công

Viết lại dựa trên dự án **ESP32_FC**, nhánh **KyThuatUAV_FC_level_1**,
Copyright (C) 2026 **Nguyễn Văn Quý** (Kỹ Thuật UAV), giấy phép GPL-3.0. Bản gốc
học cách ước lượng góc bằng Kalman 1D và PID xếp tầng từ **Carbon Aeronautics**.
Firmware này cũng theo giấy phép GPL-3.0.

Phần cứng, chân pin, hệ số PID, tham số Kalman và các giới hạn được giữ **đúng như
bản gốc**, vì đó là bộ số đã bay được trên khung này.

## Các file

| File | Nội dung | Note liên quan |
|---|---|---|
| `LearnFC/LearnFC.ino` | khởi động, 3 task FreeRTOS, vòng điều khiển 500 Hz, arm/disarm, chế độ bay | `01-kien-truc-fc.md` |
| `LearnFC/config.h` | **mọi thông số cần chỉnh**: chân pin, kênh, PID, giới hạn, debug | |
| `LearnFC/attitude_kf.h` | Kalman 1D ước lượng roll/pitch, góc từ gia tốc kế, gia tốc thẳng đứng | `04-kalman.md` |
| `LearnFC/altitude_kf.h` | Kalman 2 trạng thái ước lượng độ cao và tốc độ lên xuống | `04-kalman.md` |
| `LearnFC/pid.h` | PID rời rạc (tích phân hình thang, sai phân lùi, kẹp) và PID độ cao | `05-pid.md` |
| `LearnFC/mixer.h` | trộn lệnh cho khung quad X, sơ đồ motor | `01-kien-truc-fc.md` |
| `LearnFC/icm20602.*` | driver ICM-20602 qua SPI, hiệu chỉnh gyro và gia tốc kế | `02-icm20602.md` |
| `LearnFC/bmp388.*` | driver BMP388 qua I2C, bù nhiệt và áp suất theo datasheet | `03-bmp388.md` |
| `LearnFC/sbus.*` | giải mã SBUS | `06-giao-tiep.md` |
| `LearnFC/esc_pwm.*` | xuất PWM 391 Hz cho ESC | `06-giao-tiep.md` |
| `tests/` | kiểm thử thuật toán trên máy tính | |

Bốn file `.h` thuật toán (`attitude_kf`, `altitude_kf`, `pid`, `mixer`) không phụ
thuộc Arduino, nên biên dịch và kiểm thử được ngay trên máy tính.

## Khác gì so với bản gốc

Luồng điều khiển giống bản gốc. Những chỗ mình làm khác đều có lý do từ quá trình
tìm hiểu:

| Chỗ thay đổi | Bản gốc | LearnFC | Lý do |
|---|---|---|---|
| Đọc ICM-20602 | ghép byte bằng `(SPI.transfer() << 8) \| SPI.transfer()` | đọc liền 14 byte vào mảng rồi mới ghép | C++ không quy định vế nào của `\|` được tính trước, byte cao/thấp có thể bị đảo; đọc liền thì gia tốc và gyro cùng một thời điểm |
| Nguồn xung nhịp ICM-20602 | `PWR_MGMT_1 = 0x00` | `0x01` | datasheet yêu cầu CLKSEL = 001 để gyro đạt chất lượng đầy đủ |
| Chú thích DLPF | ghi `0x07 = 2.5 Hz` | sửa thành 3281 Hz | theo bảng thanh ghi CONFIG trong datasheet |
| Kalman độ cao | thư viện BasicLinearAlgebra | tự khai triển ma trận 2x2 | bỏ được thư viện ngoài; kết quả giống hệt (đã kiểm thử) |
| SBUS | chỉ báo mất sóng khi lâu không có khung | xét thêm bit failsafe trong khung | nhiều receiver khi mất sóng vẫn gửi khung đều và chỉ bật bit này |
| Chuyển ANGLE sang ALT HOLD | khâu I của PID độ cao bắt đầu từ 0, ga tụt | nạp sẵn khâu I bằng mức ga đang bay | tránh drone bị hẫng khi gạt công tắc giữa chừng (bumpless transfer) |
| Điều kiện arm | công tắc + ga thấp | thêm: drone không nghiêng quá 25° | tránh arm khi drone đang bị lật |
| Tổ chức code | biến toàn cục rải ở nhiều file | thông số gom về `config.h`, mỗi bộ lọc / PID là một `struct` | dễ đọc, dễ kiểm thử |
| Core ESP32 | chỉ chạy với core 2.x (`ledcSetup`) | chạy được với cả core 2.x và 3.x | core 3.x đã bỏ `ledcSetup` |

## Biên dịch và nạp

Linh kiện, sơ đồ mạch, bảng nối dây và cách cài Arduino IDE từng bước: xem
[PHAN-CUNG.md](PHAN-CUNG.md). Tóm tắt:

1. Arduino IDE, cài board **esp32 by Espressif** (bản 2.x hoặc 3.x). Không cần thư
   viện ngoài.
2. Mở `LearnFC/LearnFC.ino`, chọn board **ESP32 Dev Module**, rồi nạp.
3. Serial Monitor đặt 500000 baud.

## Các bước thử an toàn (THÁO CÁNH)

1. Bật `MOTOR_TEST` trong `config.h`: từng motor quay nhẹ theo thứ tự M1 → M4.
   Kiểm tra vị trí và chiều quay đúng sơ đồ trong `mixer.h`.
2. Bật `CALIBRATE_ACCEL`, đặt drone nằm phẳng, chép 3 dòng in ra vào `config.h`.
3. Bật `DEBUG_ATTITUDE`, nghiêng drone bằng tay: nghiêng phải thì roll dương,
   chúi mũi thì pitch dương.
4. Bật `DEBUG_RC`: kiểm tra các kênh, arm/disarm và chế độ bay. Tắt tay điều khiển
   để xem có vào FAILSAFE không.
5. Bật `DEBUG_ALTITUDE`, nâng drone lên xuống bằng tay để xem độ cao ước lượng.
6. Bật `DEBUG_LOOP`: chu kì vòng điều khiển phải luôn khoảng 2000 us.

Chỉ lắp cánh khi cả 6 bước trên đều đúng.

## Kiểm thử

Đã làm trên máy tính:

- **Thuật toán khớp với mô phỏng.** `tests/test_algorithms.cpp` chạy Kalman góc,
  Kalman độ cao và hai loại PID trên cùng một chuỗi đầu vào với
  `simulation/fc_algorithms.py`. Sai lệch lớn nhất: góc 7.6e-5 độ, độ cao
  6.0e-5 cm, vz 4.6e-5 cm/s, lệnh PID dưới 0.01. Phần lệch nhỏ này đến từ việc C++
  dùng `float` còn Python dùng `double`.
- **Mixer** đúng chiều cho cả roll, pitch, yaw, và kẹp đúng giới hạn.
- **SBUS**: cách giải mã mới cho kết quả giống hệt cách giải mã từng bit của bản
  gốc trên 1000 khung ngẫu nhiên.
- **Cú pháp**: tất cả các file biên dịch sạch với g++, dùng header giả lập
  Arduino/FreeRTOS, ở cả hai nhánh code cho core 2.x và 3.x.

```
cd tests
g++ -std=c++17 -O2 -I../LearnFC test_algorithms.cpp -o test_algorithms
./test_algorithms > cpp.csv
python compare_with_python.py cpp.csv
```

**Chưa làm:** biên dịch bằng toolchain ESP32 thật, chạy trên mạch, bay thử.
