# Tìm hiểu bộ điều khiển bay quadcopter: cảm biến, Kalman và PID

Repo ghi lại quá trình mình (Lê Quang Hưng, MSSV 202416508) tìm hiểu kiến thức nền
về bộ điều khiển bay (flight controller) cho drone 4 cánh, trong khuôn khổ học phần
**Project 1 (IT3150)**, Đại học Bách khoa Hà Nội.

Repo gồm ghi chú lý thuyết và mô phỏng Python. Cả hai đều dựa trên việc đọc và phân
tích mã nguồn mở **ESP32_FC**, bản `KyThuatUAV_FC_level_1`.

## Ghi công

Repo này **không** chứa firmware gốc. Mọi phân tích đều dựa trên:

- **ESP32_FC: Mạch bay ESP32, Kỹ Thuật UAV**. Tác giả Nguyễn Văn Quý, © 2026, giấy
  phép GPL-3.0. Mình học chủ yếu từ bản `KyThuatUAV_FC_level_1`.
- Chính dự án trên học cách ước lượng góc bằng Kalman 1D và cấu trúc PID xếp tầng từ
  tài liệu của **Carbon Aeronautics** (https://github.com/CarbonAeronautics).

File `simulation/fc_algorithms.py` viết lại một số thuật toán của firmware gốc bằng
Python, nên repo này cũng dùng giấy phép **GPL-3.0** (xem [LICENSE](LICENSE)).

## Nội dung

```
notes/                     ghi chú lý thuyết
├── 01-kien-truc-fc.md     phần cứng, task FreeRTOS, vòng điều khiển 500 Hz, mixer, chế độ bay
├── 02-icm20602.md         IMU: gyro, gia tốc kế, thanh ghi, DLPF, hiệu chỉnh
├── 03-bmp388.md           baro: áp suất ra độ cao, OSR/ODR/IIR, bù nhiệt
├── 04-kalman.md           Kalman 1D cho góc, Kalman 2 trạng thái cho độ cao
├── 05-pid.md              PID rời rạc, xếp tầng angle → rate, PID độ cao
└── 06-giao-tiep.md        SPI, I2C, SBUS/CRSF, PWM/DShot

simulation/                mô phỏng Python (xem simulation/README.md)
├── fc_algorithms.py       thuật toán của firmware viết lại bằng Python
├── sim_kalman_angle.py    mô phỏng 1: ước lượng góc
├── sim_kalman_altitude.py mô phỏng 2: ước lượng độ cao
├── sim_pid_cascade.py     mô phỏng 3: PID xếp tầng trục roll
└── figures/               ảnh kết quả

uno-q/                     code thử nghiệm trên Arduino UNO Q (đang bổ sung)
```

## Kết quả mô phỏng chính

| Mô phỏng | Kết quả |
|---|---|
| Kalman góc | RMSE 1.78° (chỉ gia tốc kế: 6.12°; chỉ gyro: 8.87° và trôi dần). Khi hội tụ, bộ lọc tương đương complementary filter với τ ≈ 3 s |
| Kalman độ cao | RMSE độ cao 4.0 cm (baro thô: 10.2 cm); RMSE vz 2.2 cm/s. Kiểm chứng được lý do firmware correct ở mọi vòng 500 Hz |
| PID xếp tầng | Với hệ số của firmware: vọt lố 0.5 %, xác lập 0.58 s. Bỏ khâu D thì hệ mất ổn định do trễ của DLPF 5 Hz |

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

## Tài liệu tham khảo chính

- TDK InvenSense, *ICM-20602 Datasheet*, DS-000176 v1.1.
- Bosch Sensortec, *BMP388 Datasheet*, BST-BMP388-DS001 rev 1.7.
- Nguyễn Văn Quý, *ESP32_FC: Mạch bay ESP32*, mã nguồn và tài liệu tự học kèm theo.
- Carbon Aeronautics, tài liệu và mã nguồn về drone tự làm, https://github.com/CarbonAeronautics.
