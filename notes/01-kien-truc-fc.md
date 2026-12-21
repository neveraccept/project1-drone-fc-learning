# 01. Kiến trúc bộ điều khiển bay KyThuatUAV_FC_level_1

Ghi chú khi đọc mã nguồn `CODE_FC/KyThuatUAV_FC_level_1` trong dự án
[ESP32_FC](https://github.com/KyThuatUAV/ESP32_FC) (tác giả Nguyễn Văn Quý, GPL-3.0).
Mới bắt đầu thì nên đọc [00-nhap-mon.md](00-nhap-mon.md) trước.

Các notes nhắc tới tên file của firmware gốc. Repo này không chứa firmware gốc, nhưng
mỗi file đều có phần tương ứng trong firmware LearnFC (thư mục
[`firmware/LearnFC/`](../firmware/LearnFC/)) để đọc song song:

| File trong firmware gốc | Tương ứng trong LearnFC |
|---|---|
| `KyThuatUAV_FC_level_1.ino` (cấu hình, setup, các task) | `config.h`, `LearnFC.ino` |
| `control_task.ino` | `LearnFC.ino` (hàm `control_task`), `mixer.h` |
| `imu_icm20602.ino` | `icm20602.cpp`, `attitude_kf.h` |
| `altitude_kf.ino` | `altitude_kf.h` |
| `baro_bmp388.ino` | `bmp388.cpp` |
| `pid.ino` | `pid.h` |
| `rc_sbus.ino` | `sbus.cpp` |
| `esc_output.ino` | `esc_pwm.cpp` |

## Phần cứng

| Khối | Linh kiện | Giao tiếp | Chân ESP32 |
|---|---|---|---|
| Vi điều khiển | ESP32-WROOM (2 nhân Xtensa LX6, 240 MHz) | — | — |
| IMU | ICM-20602 | SPI 10 MHz | CS 5, SCK 18, MOSI 23, MISO 19 |
| Áp suất | BMP388 | I2C, địa chỉ 0x76 | SDA 21, SCL 22 |
| Bộ thu | SBUS (tín hiệu đảo) | UART2 100000 baud 8E2 | RX 35 |
| ESC × 4 | PWM chuẩn | LEDC 391 Hz, 11 bit | 27, 26, 25, 33 |

Danh sách linh kiện đầy đủ và bảng nối dây xem
[firmware/PHAN-CUNG.md](../firmware/PHAN-CUNG.md).

## Chia tác vụ FreeRTOS

| Task | Nhân | Ưu tiên | Chu kì | Việc |
|---|---|---|---|---|
| `control_task` | 1 | 5 | 2 ms (500 Hz) | IMU → góc → KF độ cao → RC → arm/mode → PID → mixer → ESC |
| `rc_task` | 0 | 4 | 2 ms | giải mã SBUS |
| `baro_task` | 0 | 2 | 10 ms (100 Hz) | đọc BMP388, in debug |

Những điểm đáng học:
- **Nhân 1 chỉ chạy vòng điều khiển.** Việc in Serial nằm ở nhân 0, nên bật debug
  cũng không làm lệch nhịp PID.
- `vTaskDelayUntil` giữ chu kì cố định. Nó tốt hơn `delay()` vì không cộng dồn thời
  gian thực thi của mỗi vòng.
- Dữ liệu dùng chung giữa các task được bảo vệ bằng **mutex** (`mtx_rc`, `mtx_baro`,
  `mtx_tlm`). Các task lấy mutex với timeout 0: không lấy được thì dùng giá trị vòng
  trước, vòng điều khiển không bao giờ phải chờ.
- Biến dùng chung có tiền tố `shared_`. Bản chụp để in debug có tiền tố `tlm_`.

## Thứ tự một vòng điều khiển (`control_task.ino`)

1. `imu_update()`: đọc gyro và gia tốc, chạy Kalman 1D cho roll và pitch.
2. Tính gia tốc thẳng đứng trong hệ trái đất:

   Gia tốc kế đo trong **hệ thân máy** (gắn với drone). Muốn biết drone đang tăng
   tốc lên hay xuống, cần chiếu ba thành phần đó lên **trục thẳng đứng của mặt đất**
   rồi trừ đi trọng lực:

```math
a_{z}^{E} = -\sin\theta \, a_x^{B} + \cos\theta \sin\phi \, a_y^{B} + \cos\theta \cos\phi \, a_z^{B} - 1
```

   | Ký hiệu | Ý nghĩa |
   |---|---|
   | $`a_x^{B},\ a_y^{B},\ a_z^{B}`$ | gia tốc đo theo 3 trục **thân máy** (đơn vị g) |
   | $`a_{z}^{E}`$ | gia tốc theo phương thẳng đứng của **mặt đất**, đã trừ trọng lực (g) |
   | $`\phi,\ \theta`$ | góc roll và pitch từ Kalman 1D |
   | $`-1`$ | trừ 1 g trọng lực: drone đứng yên thì $`a_{z}^{E} = 0`$ |

   Ba hệ số $`-\sin\theta`$, $`\cos\theta\sin\phi`$, $`\cos\theta\cos\phi`$ chính
   là hàng cuối của ma trận quay từ hệ thân máy sang hệ mặt đất (khi bỏ qua yaw).
   Kết quả được đưa vào Kalman độ cao, đổi sang cm/s² bằng cách nhân 981.

   ```
   acc_earth_z = −sin(θ)·ax + cos(θ)·sin(φ)·ay + cos(θ)·cos(φ)·az − 1
   ```
3. `alt_kf_update()`: Kalman độ cao, chạy ở **mọi** vòng.
4. `rc_fetch_and_map()`: đọc tay điều khiển, lọc mượt setpoint với hệ số 0.05
   (hằng số thời gian khoảng 40 ms).
5. Arm/disarm và chọn chế độ bay. Chỉ arm khi công tắc **vừa gạt vào** nấc 2 và ga
   đang ở mức thấp nhất. Nhờ vậy cắm pin lúc công tắc đang bật cũng không tự arm.
6. PID theo chế độ: ANGLE, ALT HOLD hoặc FAILSAFE.
7. Mixer quad X, kẹp giới hạn rồi xuất ESC.

## Mixer quad X

Mixer chuyển 4 lệnh điều khiển (ga $`T`$, roll, pitch, yaw) thành 4 lệnh riêng cho
từng motor. Muốn hiểu dấu +/− trong mixer thì phải biết vị trí của từng motor.

### Vị trí và chiều quay của motor

Theo sơ đồ khung đi kèm dự án (`Tài liệu kèm theo/Sơ đồ/sơ đồ virex v8.png`), trục X
hướng về phía trước, trục Y hướng sang phải:

```
          Trước (trục X)
      M3 (GPIO25)      M1 (GPIO27)
             \          /
              \        /
               [  FC  ]          ──► Phải (trục Y)
              /        \
             /          \
      M2 (GPIO26)      M4 (GPIO33)
            Sau
```

| Motor | Vị trí | Chân ESP32 | Cặp quay cùng chiều |
|---|---|---|---|
| M1 | trước phải | GPIO 27 | M1, M2 (chéo nhau) |
| M2 | sau trái | GPIO 26 | M1, M2 |
| M3 | trước trái | GPIO 25 | M3, M4 (chéo nhau) |
| M4 | sau phải | GPIO 33 | M3, M4 |

### Ma trận phân phối

```math
\begin{bmatrix} m_1 \\ m_2 \\ m_3 \\ m_4 \end{bmatrix}
=
\begin{bmatrix}
1 & -1 & -1 & -1 \\
1 & +1 & +1 & -1 \\
1 & +1 & -1 & +1 \\
1 & -1 & +1 & +1
\end{bmatrix}
\begin{bmatrix} T \\ u_{roll} \\ u_{pitch} \\ u_{yaw} \end{bmatrix}
```

```
esc_1 = T − u_roll − u_pitch − u_yaw
esc_2 = T + u_roll + u_pitch − u_yaw
esc_3 = T + u_roll − u_pitch + u_yaw
esc_4 = T − u_roll + u_pitch + u_yaw
```

Cách đọc từng cột của ma trận:

- **Cột roll** $`(-, +, +, -)`$: tăng ga hai motor bên **trái** (M2, M3), giảm ga hai
  motor bên **phải** (M1, M4). Bên trái nâng lên nên drone nghiêng sang phải.
- **Cột pitch** $`(-, +, -, +)`$: tăng ga hai motor phía **sau** (M2, M4), giảm ga hai
  motor phía **trước** (M1, M3). Đuôi nâng lên nên drone chúi mũi xuống.
- **Cột yaw** $`(-, -, +, +)`$: tăng ga cặp chéo M3, M4 và giảm ga cặp chéo M1, M2.
  Hai cặp quay ngược chiều nhau, nên mômen phản lực của chúng không còn triệt tiêu
  và drone xoay quanh trục đứng.

Trong mỗi cột có hai dấu + và hai dấu −, nên tổng lực nâng của 4 motor gần như
không đổi. Nhờ vậy lệnh roll, pitch, yaw không làm drone bị bốc lên hay tụt xuống.

> Lưu ý khi đọc tài liệu gốc: mục 5.5 của `TAI_LIEU_TU_HOC.docx` viết "động cơ 1 và 4
> quay cùng chiều". Theo cột yaw của chính ma trận đó và theo sơ đồ khung, cặp quay
> cùng chiều là **M1 và M2** (một cặp chéo), cặp còn lại là **M3 và M4**.

### Quy đổi giá trị ESC sang độ rộng xung

Dải ESC: 800 (chưa arm), 900 (mức thấp nhất khi đã arm), 1600 (mức cao nhất).
Bộ LEDC của ESP32 chạy ở 391 Hz với độ phân giải 11 bit ($`2^{11} = 2048`$ mức), nên
mỗi đơn vị dài:

```math
T_{pwm} = \frac{1}{391\ \text{Hz}} \approx 2557.5\ \mu s,
\qquad
\Delta_{pwm} = \frac{T_{pwm}}{2^{11}} = \frac{2557.5}{2048} \approx 1.249\ \mu s
```

Độ rộng xung ứng với giá trị $`m`$ ghi vào ESC:

```math
t_{xung} = m \cdot \Delta_{pwm}
\quad\Rightarrow\quad
800 \mapsto 999\ \mu s,
\qquad
1600 \mapsto 1998\ \mu s
```

```
T_pwm = 1/391 ≈ 2557.5 µs      Δ = 2557.5 / 2048 ≈ 1.249 µs/đơn vị
800  → 999 µs     1600 → 1998 µs
```

Như vậy dải 800–1600 tương ứng xung khoảng 1000–2000 µs, đúng chuẩn PWM của ESC.

## Các chế độ bay

| Chế độ | Ga | Roll/Pitch | Yaw |
|---|---|---|---|
| ANGLE | cần ga × 0.8 | PID góc → PID tốc độ góc | PID tốc độ góc |
| ALT HOLD | `ESC_IDLE + pid_climb(vz, vz_sp)` | như ANGLE | như ANGLE |
| FAILSAFE (mất sóng) | hạ với tốc độ −60 cm/s | giữ góc 0 | giữ tốc độ xoay 0 |

Failsafe tự disarm khi ga đã ở mức thấp nhất, |vz| < 5 cm/s và đã quá 2 giây. Nếu
không có baro thì mất sóng là tắt máy ngay.
