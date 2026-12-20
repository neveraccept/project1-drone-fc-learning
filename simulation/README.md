# Mô phỏng Python

Ba mô phỏng này chạy lại đúng thuật toán của firmware `KyThuatUAV_FC_level_1`
trên dữ liệu cảm biến giả lập. Phần chuyển thuật toán từ C++ sang Python nằm trong
[`fc_algorithms.py`](fc_algorithms.py). Mỗi hàm trong file ghi rõ nó ứng với hàm
nào trong mã gốc.

## Cách chạy

```bash
cd simulation
pip install -r requirements.txt
python sim_kalman_angle.py
python sim_kalman_altitude.py
python sim_pid_cascade.py
```

Ảnh được lưu vào `figures/`. Bộ sinh số ngẫu nhiên dùng seed cố định, nên mỗi lần
chạy đều cho cùng một kết quả.

## 1. Kalman 1D ước lượng góc (`sim_kalman_angle.py`)

Bài mô phỏng so sánh ba cách ước lượng góc roll: chỉ dùng gia tốc kế, chỉ tích
phân gyro, và bộ lọc Kalman 1D của firmware (`imu_kalman_1d`).

| Cách ước lượng | RMSE (độ) |
|---|---|
| Chỉ gia tốc kế | 6.12 |
| Chỉ tích phân gyro | 8.87 (trôi 15.9° sau 46 s) |
| **Kalman 1D (firmware)** | **1.78** |

Rút ra:
- Khi bộ lọc đã hội tụ, độ lợi Kalman giữ nguyên ở **K ≈ 0.00067**. Lúc đó Kalman 1D
  hoạt động như một complementary filter với α = 1 − K và hằng số thời gian
  τ = dt·(1−K)/K ≈ **3 s**. Có thể tính gần đúng τ ≈ σ_meas / σ_rate = 3/1.
- σ_meas cho biết bộ lọc tin gia tốc kế đến mức nào. Khi σ_meas nhỏ (0.5°), bias
  gyro được kéo về nhanh hơn. Đổi lại, góc ước lượng bị sai theo gia tốc ngang (sai
  tới 8.8° khi có gia tốc ngang 0.15 g). Khi σ_meas lớn (15°), bộ lọc trôi theo bias
  gyro. Giá trị 3° của firmware cho RMSE nhỏ nhất trong ba giá trị đã thử.

Ảnh: `kalman_angle_compare.png`, `kalman_angle_sigma_sweep.png`, `kalman_angle_gain.png`.

## 2. Kalman độ cao (`sim_kalman_altitude.py`)

Bài mô phỏng kết hợp độ cao baro BMP388 (50 Hz, nhiễu 10 cm) với gia tốc thẳng
đứng từ IMU để ước lượng độ cao `z` và tốc độ lên xuống `vz` (`alt_kf_update`).

| | RMSE z (cm) | RMSE vz (cm/s) |
|---|---|---|
| Baro thô / đạo hàm baro | 10.16 | 495.96 |
| **KF firmware** | **4.04** | **2.21** |

Thí nghiệm B kiểm chứng ghi chú ở đầu file `altitude_kf.ino`. Tác giả viết rằng
firmware chạy cả predict lẫn correct ở mọi vòng 500 Hz, vì nếu chỉ correct lúc có
mẫu baro mới (50 Hz) thì vz sẽ bám kém. Mô phỏng cho kết quả khớp với ghi chú đó:

| Cấu hình | RMSE z | RMSE vz |
|---|---|---|
| Correct 500 Hz, σ_acc = 4 (firmware) | 4.04 | 2.21 |
| Correct 50 Hz, σ_acc = 4 | 9.31 | 3.03 |
| Correct 50 Hz, σ_acc = 12 (tăng khoảng 3 lần như ghi chú gợi ý) | 4.20 | 2.24 |

Thí nghiệm C cho thấy bias gia tốc ảnh hưởng mạnh tới vz. Độ lợi K_vz của bộ lọc rất
nhỏ (≈ 0.00027), nên chỉ cần bias **0.005 g** là vz đã lệch khoảng **19 cm/s** khi
drone đứng yên. Vì vậy bước hiệu chỉnh gia tốc kế (`ACC_OFFSET_*`) rất quan trọng
cho chế độ ALT HOLD.

Ảnh: `kalman_altitude.png`, `kalman_altitude_correct_rate.png`, `kalman_altitude_acc_bias.png`.

## 3. PID xếp tầng (`sim_pid_cascade.py`)

Bài mô phỏng chạy vòng angle → rate trên một trục roll, có trễ động cơ, có DLPF
5 Hz của gyro và có Kalman 1D trong vòng kín.

| Thí nghiệm | Kết quả |
|---|---|
| A. Hệ số firmware (Kp=0.5, Ki=1.4, Kd=0.03; Kp_tilt=10), bậc thang 10° | vọt lố 0.5 %, thời gian lên ~196 ms, xác lập 5 % sau 0.58 s |
| B. Kp_rate = 0.2 / 0.5 / 1.2 | Kp nhỏ thì vọt lố 5.4 % và xác lập chậm (0.92 s) |
| C. Ki_rate = 0 / 1.4 / 4, có mômen nhiễu 30 mN·m | Khi Ki = 0, góc lệch 2.23° mãi không về 0. Khi có Ki, sai số tĩnh về 0 |
| D. Kd_rate = 0 / 0.03 / 0.08 | **Kd = 0 thì hệ dao động mất ổn định**: DLPF 5 Hz và trễ động cơ làm pha bị trễ, cần khâu D để bù |

Ảnh: `pid_step_firmware.png`, `pid_kp_sweep.png`, `pid_integral_disturbance.png`, `pid_kd_sweep.png`.

## Giả thiết

Các con số dưới đây là **giả thiết hoặc ước lượng**, chưa đo trên drone thật:

- **IMU:** nhiễu gyro 0.05 °/s (datasheet ghi 0.04 °/s-rms ở băng thông 100 Hz).
  Bias gyro còn sót 0.3 °/s, trôi thêm 0.002 °/s mỗi giây. Nhiễu gia tốc kế, tính cả
  rung động cơ, là 0.1 g.
- **Baro:** nhiễu 10 cm. Datasheet BMP388 ghi khoảng 0.9 Pa rms ở OSR ×8 với IIR hệ
  số 3, tương đương khoảng 7.5 cm; mô phỏng cộng thêm nhiễu luồng gió.
- **Mô hình trục roll:** J = 0.0025 kg·m², lực đẩy 0.0086 N cho mỗi đơn vị ESC, cánh
  tay đòn 0.078 m, hằng số thời gian động cơ 30 ms, mômen nhiễu 30 mN·m.
- Gyro đi qua bộ lọc bậc 1 có tần số cắt 5 Hz, mô phỏng `IMU_DLPF_GYRO = 0x06`.

Vì vậy mô phỏng chỉ dùng để hiểu **xu hướng** và vai trò của từng tham số. Không
dùng các con số này để chỉnh hệ số khi bay thật.
