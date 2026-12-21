# Tìm hiểu bộ điều khiển bay quadcopter: cảm biến, Kalman và PID

Repo ghi lại quá trình mình (Lê Quang Hưng, MSSV 202416508) tìm hiểu kiến thức nền
về bộ điều khiển bay (flight controller) cho drone 4 cánh, trong khuôn khổ học phần
**Project 1 (IT3150)**, Đại học Bách khoa Hà Nội.

Repo gồm ba phần, đều dựa trên việc đọc và phân tích mã nguồn mở **ESP32_FC**, bản
`KyThuatUAV_FC_level_1`:

1. **Ghi chú lý thuyết** (`notes/`): cảm biến, Kalman, PID, giao tiếp.
2. **Mô phỏng Python** (`simulation/`): kiểm chứng các thuật toán bằng số liệu khi
   chưa bay thử drone thật.
3. **Firmware LearnFC** (`firmware/`): firmware bay cho ESP32 mình viết lại dựa trên
   những gì đã tìm hiểu, kèm kiểm thử trên máy tính. Chưa bay thử.

## Ghi công

Repo này **không** chứa firmware gốc. Mọi phân tích và firmware LearnFC đều dựa trên:

- **ESP32_FC: Mạch bay ESP32, Kỹ Thuật UAV**. Tác giả Nguyễn Văn Quý, © 2026, giấy
  phép GPL-3.0. Mình học chủ yếu từ bản `KyThuatUAV_FC_level_1`.
- Chính dự án trên học cách ước lượng góc bằng Kalman 1D và cấu trúc PID xếp tầng từ
  tài liệu của **Carbon Aeronautics** (https://github.com/CarbonAeronautics).

File `simulation/fc_algorithms.py` và firmware LearnFC viết lại thuật toán của
firmware gốc, nên repo này cũng dùng giấy phép **GPL-3.0** (xem [LICENSE](LICENSE)).

## Bắt đầu từ đâu

1. **Mới làm quen với drone:** đọc [notes/00-nhap-mon.md](notes/00-nhap-mon.md) trước. Note
   này giải thích drone 4 cánh bay thế nào và gợi ý thứ tự đọc các note còn lại.
2. **Muốn thấy thuật toán chạy:** cài Python rồi chạy 3 mô phỏng (mục
   [Chạy mô phỏng](#chạy-mô-phỏng)), xem hình trong `simulation/figures/`.
3. **Muốn nạp vào mạch:** đọc [firmware/PHAN-CUNG.md](firmware/PHAN-CUNG.md) (nối dây,
   cài Arduino IDE), rồi [firmware/README.md](firmware/README.md) (các bước thử an toàn).
4. **Gặp từ lạ:** tra [notes/thuat-ngu.md](notes/thuat-ngu.md).

## Nội dung

```
notes/                     ghi chú lý thuyết
├── 00-nhap-mon.md         drone 4 cánh bay thế nào, vòng điều khiển, lộ trình đọc
├── 01-kien-truc-fc.md     phần cứng, task FreeRTOS, vòng điều khiển 500 Hz, mixer, chế độ bay
├── 02-icm20602.md         IMU: gyro, gia tốc kế, thanh ghi, DLPF, hiệu chỉnh
├── 03-bmp388.md           baro: áp suất ra độ cao, OSR/ODR/IIR, bù nhiệt
├── 04-kalman.md           Kalman 1D cho góc, Kalman 2 trạng thái cho độ cao
├── 05-pid.md              PID rời rạc, xếp tầng angle → rate, PID độ cao
├── 06-giao-tiep.md        SPI, I2C, SBUS/CRSF, PWM/DShot
└── thuat-ngu.md           thuật ngữ và từ viết tắt

simulation/                mô phỏng Python (xem simulation/README.md)
├── fc_algorithms.py       thuật toán của firmware viết lại bằng Python
├── sim_kalman_angle.py    mô phỏng 1: ước lượng góc
├── sim_kalman_altitude.py mô phỏng 2: ước lượng độ cao
├── sim_pid_cascade.py     mô phỏng 3: PID xếp tầng trục roll
└── figures/               ảnh kết quả

firmware/                  firmware LearnFC viết lại cho ESP32 (xem firmware/README.md)
├── PHAN-CUNG.md           linh kiện, sơ đồ mạch, bảng nối dây, cài Arduino IDE
├── LearnFC/               mã nguồn Arduino: config, driver cảm biến, Kalman, PID, mixer
└── tests/                 kiểm thử thuật toán trên máy tính, so với bản Python

datasheets/                datasheet ESP32, ICM-20602, BMP388, Arduino UNO Q

uno-q/                     định hướng dùng Arduino UNO Q cho Project 2
```

## Kết quả mô phỏng chính

| Mô phỏng | Kết quả |
|---|---|
| Kalman góc | RMSE 1.78° (chỉ gia tốc kế: 6.12°; chỉ gyro: 8.87° và trôi dần). Khi hội tụ, bộ lọc tương đương complementary filter với τ ≈ 3 s |
| Kalman độ cao | RMSE độ cao 4.0 cm (baro thô: 10.2 cm); RMSE vz 2.2 cm/s. Kiểm chứng được lý do firmware correct ở mọi vòng 500 Hz |
| PID xếp tầng | Với hệ số của firmware: vọt lố 0.5 %, xác lập 0.58 s. Bỏ khâu D thì hệ mất ổn định do trễ của DLPF 5 Hz |

Phần Kalman và PID của firmware LearnFC cho kết quả trùng với bản Python dùng trong
mô phỏng (sai lệch góc dưới 0.0001°), nên các kết quả trên cũng đúng cho hai khối này
của LearnFC.

Thông số mô hình là giả thiết, chưa đo trên drone thật. Chi tiết xem
[simulation/README.md](simulation/README.md).

## Chạy mô phỏng

```bash
cd simulation
pip install -r requirements.txt
python sim_kalman_angle.py
python sim_kalman_altitude.py
python sim_pid_cascade.py
```

## Chạy kiểm thử firmware

Cần `g++` và Python (đã cài thư viện của mô phỏng):

```bash
cd firmware/tests
g++ -std=c++17 -O2 -I../LearnFC test_algorithms.cpp -o test_algorithms
./test_algorithms > cpp.csv
python compare_with_python.py cpp.csv
```

Nạp firmware vào ESP32: mở `firmware/LearnFC/LearnFC.ino` bằng Arduino IDE. Trước khi
lắp cánh, làm theo các bước thử an toàn trong [firmware/README.md](firmware/README.md).

## Tài liệu tham khảo chính

- TDK InvenSense, *ICM-20602 Datasheet*, DS-000176 v1.1.
- Bosch Sensortec, *BMP388 Datasheet*, BST-BMP388-DS001 rev 1.7.
- Nguyễn Văn Quý, *ESP32_FC: Mạch bay ESP32*, mã nguồn và tài liệu tự học kèm theo.
- Carbon Aeronautics, tài liệu và mã nguồn về drone tự làm, https://github.com/CarbonAeronautics.
