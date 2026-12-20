# 04. Bộ lọc Kalman trong firmware

Kalman là bộ ước lượng trạng thái đệ quy. Mỗi bước gồm hai phần:

1. **Dự đoán (predict):** dùng mô hình và đầu vào để đoán trạng thái mới. Độ bất
   định P tăng thêm một lượng Q.
2. **Hiệu chỉnh (correct):** so với phép đo z. Độ lợi K quyết định tin phép đo đến
   đâu. Sau bước này P giảm.

```
Dự đoán:     x⁻ = F x + G u            P⁻ = F P Fᵀ + Q
Hiệu chỉnh:  K  = P⁻ Hᵀ (H P⁻ Hᵀ + R)⁻¹
             x  = x⁻ + K (z − H x⁻)     P  = (I − K H) P⁻
```

Q lớn nghĩa là ít tin mô hình. R lớn nghĩa là ít tin phép đo.

## 1. Kalman 1D cho góc roll/pitch (`imu_kalman_1d`)

Firmware học cách làm này từ tài liệu của Carbon Aeronautics.

| Thành phần | Ý nghĩa | Giá trị |
|---|---|---|
| Trạng thái x | góc (độ) | |
| Đầu vào u | tốc độ góc gyro đã trừ bias | |
| F, G | 1, dt | dt = 0.002 s |
| Q | (dt · σ_rate)² | σ_rate = 1 °/s |
| Phép đo z | góc tính từ gia tốc kế | |
| R | σ_meas² | σ_meas = 3° |
| P ban đầu | 2² | |

```c
state    += dt * rate;
variance += dt*dt * 1*1;
gain      = variance / (variance + 3*3);
state    += gain * (measure - state);
variance  = (1 - gain) * variance;
```

### Liên hệ với complementary filter

Q và R là hằng số nên P hội tụ về một giá trị cố định, nghiệm của phương trình
Riccati vô hướng `P⁻² − q P⁻ − q r = 0`. Khi đó K cũng không đổi, và bộ lọc trở thành:

```
x_k = (1 − K)·(x_{k−1} + dt·ω) + K·z
```

Đây chính là **complementary filter** với α = 1 − K. Thay số của firmware:
**K ≈ 0.00067**, α ≈ 0.99933, và hằng số thời gian τ = dt(1−K)/K ≈ **3 s**, gần
đúng bằng σ_meas/σ_rate. Ý nghĩa: với biến thiên nhanh hơn khoảng 3 s, bộ lọc tin
gyro; với biến thiên chậm hơn, bộ lọc tin gia tốc kế.

Bản level_1 dùng hai bộ lọc 1D độc lập cho roll và pitch, không ước lượng yaw.
Hai chế độ ANGLE và ALT HOLD chỉ điều khiển yaw theo tốc độ xoay nên không cần
góc yaw.

## 2. Kalman 2 trạng thái cho độ cao (`altitude_kf.ino`)

```
x = [z, vz]ᵀ (cm, cm/s)     u = a_z (cm/s², gia tốc thẳng đứng hệ trái đất)
F = [[1, dt], [0, 1]]        G = [dt²/2, dt]ᵀ
Q = G Gᵀ σ_acc²              σ_acc = 4 cm/s²
H = [1, 0]                   R = σ_baro² = 30² cm²
```

Gia tốc thẳng đứng lấy từ IMU đã xoay về hệ trái đất rồi trừ 1 g, xem
[01-kien-truc-fc.md](01-kien-truc-fc.md).

### Vì sao firmware correct ở mọi vòng 500 Hz

Baro chỉ có mẫu mới ở 50 Hz, nhưng firmware vẫn correct ở mọi vòng với giá trị baro
mới nhất. Theo lý thuyết, cách này dùng lại một phép đo nhiều lần. Tác giả ghi rõ
lý do trong code: với σ_acc = 4, P tăng rất chậm nên K rất nhỏ. Bộ lọc kéo được
ước lượng về phía baro là nhờ hiệu chỉnh 500 lần mỗi giây. Nếu chỉ correct ở 50 Hz
thì phải tăng σ_acc lên khoảng 3 lần.

Mô phỏng 2 cho kết quả khớp với giải thích này:

| Cấu hình | RMSE z | RMSE vz |
|---|---|---|
| Correct 500 Hz, σ_acc = 4 | 4.0 cm | 2.2 cm/s |
| Correct 50 Hz, σ_acc = 4 | 9.3 cm | 3.0 cm/s |
| Correct 50 Hz, σ_acc = 12 | 4.2 cm | 2.2 cm/s |

### Độ nhạy với bias gia tốc

Ở trạng thái xác lập, K_vz chỉ khoảng 0.00027. Vì vậy bias gia tốc chỉ được bù rất
chậm. Trong mô phỏng, bias 0.005 g (khoảng 5 cm/s²) làm vz lệch khoảng 19 cm/s khi
drone đứng yên. Hướng cải tiến là thêm trạng thái thứ ba để ước lượng bias gia tốc.
Bản phát triển sau, `DroneFC_CRSF_DShot_ManualAcc`, đã làm theo hướng này với bộ lọc 3 trạng thái
`[z, vz, acc_bias]`.
