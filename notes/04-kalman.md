# 04. Bộ lọc Kalman trong firmware

Kalman là bộ ước lượng trạng thái đệ quy. Mỗi bước gồm hai phần:

1. **Dự đoán (predict):** dùng mô hình và đầu vào để đoán trạng thái mới. Độ bất
   định P tăng thêm một lượng Q.
2. **Hiệu chỉnh (correct):** so với phép đo z. Độ lợi K quyết định tin phép đo đến
   đâu. Sau bước này P giảm.

**Dự đoán:**

```math
\hat{x}_k^- = F \hat{x}_{k-1} + G u_k
\qquad
P_k^- = F P_{k-1} F^\top + Q
```

**Hiệu chỉnh:**

```math
K_k = P_k^- H^\top \left( H P_k^- H^\top + R \right)^{-1}
```

```math
\hat{x}_k = \hat{x}_k^- + K_k \left( z_k - H \hat{x}_k^- \right)
\qquad
P_k = \left( I - K_k H \right) P_k^-
```

$`Q`$ lớn nghĩa là ít tin mô hình. $`R`$ lớn nghĩa là ít tin phép đo.

## 1. Kalman 1D cho góc roll/pitch (`imu_kalman_1d`)

Firmware học cách làm này từ tài liệu của Carbon Aeronautics.

| Thành phần | Ý nghĩa | Giá trị |
|---|---|---|
| Trạng thái $`x`$ | góc (độ) | |
| Đầu vào $`u`$ | tốc độ góc gyro đã trừ bias | |
| $`F,\ G`$ | $`1,\ \Delta t`$ | $`\Delta t = 0.002`$ s |
| $`Q`$ | $`(\Delta t \cdot \sigma_{rate})^2`$ | $`\sigma_{rate} = 1`$ °/s |
| Phép đo $`z`$ | góc tính từ gia tốc kế | |
| $`R`$ | $`\sigma_{meas}^2`$ | $`\sigma_{meas} = 3°`$ |
| $`P_0`$ | $`2^2`$ | |

```c
state    += dt * rate;
variance += dt*dt * 1*1;
gain      = variance / (variance + 3*3);
state    += gain * (measure - state);
variance  = (1 - gain) * variance;
```

### Liên hệ với complementary filter

Q và R là hằng số nên P hội tụ về một giá trị cố định, nghiệm của phương trình
Riccati vô hướng:

```math
\left(P^-\right)^2 - q P^- - q r = 0
\quad\Rightarrow\quad
P^- = \frac{q + \sqrt{q^2 + 4qr}}{2},
\qquad
K = \frac{P^-}{P^- + r}
```

Khi đó $`K`$ cũng không đổi, và bộ lọc trở thành:

```math
\hat{x}_k = (1 - K)\left( \hat{x}_{k-1} + \Delta t \, \omega_k \right) + K z_k
```

Đây chính là **complementary filter** với $`\alpha = 1 - K`$. Thay số của firmware:
$`K \approx 0.00067`$, $`\alpha \approx 0.99933`$, và hằng số thời gian

```math
\tau = \frac{\Delta t (1 - K)}{K} \approx 3\ \text{s} \approx \frac{\sigma_{meas}}{\sigma_{rate}}
``` Ý nghĩa: với biến thiên nhanh hơn khoảng 3 s, bộ lọc tin
gyro; với biến thiên chậm hơn, bộ lọc tin gia tốc kế.

Bản level_1 dùng hai bộ lọc 1D độc lập cho roll và pitch, không ước lượng yaw.
Hai chế độ ANGLE và ALT HOLD chỉ điều khiển yaw theo tốc độ xoay nên không cần
góc yaw.

## 2. Kalman 2 trạng thái cho độ cao (`altitude_kf.ino`)

```math
x = \begin{bmatrix} z \\ v_z \end{bmatrix} \ (\text{cm},\ \text{cm/s}),
\qquad
u = a_z \ (\text{cm/s}^2)
```

```math
F = \begin{bmatrix} 1 & \Delta t \\ 0 & 1 \end{bmatrix},
\qquad
G = \begin{bmatrix} \tfrac{1}{2}\Delta t^2 \\ \Delta t \end{bmatrix},
\qquad
H = \begin{bmatrix} 1 & 0 \end{bmatrix}
```

```math
Q = G G^\top \sigma_{acc}^2, \quad \sigma_{acc} = 4\ \text{cm/s}^2;
\qquad
R = \sigma_{baro}^2 = 30^2\ \text{cm}^2
```

Gia tốc thẳng đứng lấy từ IMU đã xoay về hệ trái đất rồi trừ 1 g, xem
[01-kien-truc-fc.md](01-kien-truc-fc.md).

### Vì sao firmware correct ở mọi vòng 500 Hz

Baro chỉ có mẫu mới ở 50 Hz, nhưng firmware vẫn correct ở mọi vòng với giá trị baro
mới nhất. Theo lý thuyết, cách này dùng lại một phép đo nhiều lần. Tác giả ghi rõ
lý do trong code: với $`\sigma_{acc} = 4`$, $`P`$ tăng rất chậm nên $`K`$ rất nhỏ. Bộ lọc kéo được
ước lượng về phía baro là nhờ hiệu chỉnh 500 lần mỗi giây. Nếu chỉ correct ở 50 Hz
thì phải tăng $`\sigma_{acc}`$ lên khoảng 3 lần.

Mô phỏng 2 cho kết quả khớp với giải thích này:

| Cấu hình | RMSE z | RMSE vz |
|---|---|---|
| Correct 500 Hz, σ_acc = 4 | 4.0 cm | 2.2 cm/s |
| Correct 50 Hz, σ_acc = 4 | 9.3 cm | 3.0 cm/s |
| Correct 50 Hz, σ_acc = 12 | 4.2 cm | 2.2 cm/s |

### Độ nhạy với bias gia tốc

Ở trạng thái xác lập, $`K_{v_z}`$ chỉ khoảng 0.00027. Vì vậy bias gia tốc chỉ được bù rất
chậm. Trong mô phỏng, bias 0.005 g (khoảng 5 cm/s²) làm vz lệch khoảng 19 cm/s khi
drone đứng yên. Hướng cải tiến là thêm trạng thái thứ ba để ước lượng bias gia tốc.
Bản phát triển sau, `DroneFC_CRSF_DShot_ManualAcc`, đã làm theo hướng này với bộ lọc 3 trạng thái
$`[z,\ v_z,\ b_{acc}]^\top`$.
