# 01. Kiến trúc bộ điều khiển bay KyThuatUAV_FC_level_1

Ghi chú khi đọc mã nguồn `ESP32_FC/CODE_FC/KyThuatUAV_FC_level_1`
(tác giả Nguyễn Văn Quý, GPL-3.0).

## Phần cứng

| Khối | Linh kiện | Giao tiếp | Chân ESP32 |
|---|---|---|---|
| Vi điều khiển | ESP32-WROOM (2 nhân Xtensa LX6, 240 MHz) | — | — |
| IMU | ICM-20602 | SPI 10 MHz | CS 5, SCK 18, MOSI 23, MISO 19 |
| Áp suất | BMP388 | I2C, địa chỉ 0x76 | SDA 21, SCL 22 |
| Bộ thu | SBUS (tín hiệu đảo) | UART2 100000 baud 8E2 | RX 35 |
| ESC × 4 | PWM chuẩn | LEDC 391 Hz, 11 bit | 27, 26, 25, 33 |

Bộ linh kiện mình có (RP3 ELRS, GOKU G55M) dùng **CRSF** và **DShot**. Bản level_1
lại dùng SBUS và PWM. Phần thuật toán (IMU, Kalman, PID, mixer) giống nhau, chỉ
khác driver bộ thu và driver ESC.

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
   `a_z = −sin(θ)·ax + cos(θ)sin(φ)·ay + cos(θ)cos(φ)·az − 1`.
3. `alt_kf_update()`: Kalman độ cao, chạy ở **mọi** vòng.
4. `rc_fetch_and_map()`: đọc tay điều khiển, lọc mượt setpoint với hệ số 0.05
   (hằng số thời gian khoảng 40 ms).
5. Arm/disarm và chọn chế độ bay. Chỉ arm khi công tắc **vừa gạt vào** nấc 2 và ga
   đang ở mức thấp nhất. Nhờ vậy cắm pin lúc công tắc đang bật cũng không tự arm.
6. PID theo chế độ: ANGLE, ALT HOLD hoặc FAILSAFE.
7. Mixer quad X, kẹp giới hạn rồi xuất ESC.

## Mixer quad X

```
esc_1 = T − u_roll − u_pitch − u_yaw
esc_2 = T + u_roll + u_pitch − u_yaw
esc_3 = T + u_roll − u_pitch + u_yaw
esc_4 = T − u_roll + u_pitch + u_yaw
```

Mỗi lệnh roll, pitch, yaw tăng ga hai motor và giảm ga hai motor còn lại, nên tổng
lực nâng gần như không đổi. Yaw dùng chênh lệch mômen phản lực giữa hai cặp motor
quay ngược chiều nhau.

Dải ESC: 800 (chưa arm), 900 (mức thấp nhất khi đã arm), 1600 (mức cao nhất). Với
LEDC 11 bit ở 391 Hz, mỗi đơn vị dài 2557 µs / 2048 ≈ 1.25 µs. Vì vậy 800–1600
tương ứng xung khoảng 1000–2000 µs, đúng chuẩn PWM của ESC.

## Các chế độ bay

| Chế độ | Ga | Roll/Pitch | Yaw |
|---|---|---|---|
| ANGLE | cần ga × 0.8 | PID góc → PID tốc độ góc | PID tốc độ góc |
| ALT HOLD | `ESC_IDLE + pid_climb(vz, vz_sp)` | như ANGLE | như ANGLE |
| FAILSAFE (mất sóng) | hạ với tốc độ −60 cm/s | giữ góc 0 | giữ tốc độ xoay 0 |

Failsafe tự disarm khi ga đã ở mức thấp nhất, |vz| < 5 cm/s và đã quá 2 giây. Nếu
không có baro thì mất sóng là tắt máy ngay.
