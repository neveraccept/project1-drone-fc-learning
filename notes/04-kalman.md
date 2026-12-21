# 04. Bộ lọc Kalman trong firmware

Kalman là bộ ước lượng trạng thái đệ quy. Ở mỗi chu kì, bộ lọc chỉ cần giá trị
ước lượng ở bước trước cùng số đo mới nhất, không phải lưu toàn bộ lịch sử. Ý tưởng
chính: ta có **hai nguồn thông tin, mỗi nguồn sai một kiểu**:

- **Mô hình chuyển động:** ví dụ "góc mới = góc cũ + tốc độ góc × thời gian". Nguồn
  này mượt, nhưng sai số cộng dồn nên càng lâu càng trôi.
- **Phép đo trực tiếp:** ví dụ góc tính từ gia tốc kế. Nguồn này không trôi, nhưng
  nhiễu và có lúc sai hẳn.

Kalman trộn hai nguồn này theo tỉ lệ phụ thuộc vào **độ tin cậy** của từng nguồn.
Độ tin cậy được biểu diễn bằng phương sai: phương sai càng lớn thì càng ít tin.

### Ý nghĩa các ký hiệu

| Ký hiệu | Tên | Ý nghĩa | Trong Kalman góc của firmware |
|---|---|---|---|
| $`\hat{x}`$ | trạng thái ước lượng | đại lượng cần tìm | góc roll (độ) |
| $`u`$ | đầu vào | thông tin dùng để dự đoán | tốc độ góc từ gyro (°/s) |
| $`F`$ | ma trận chuyển trạng thái | trạng thái tự biến đổi thế nào sau một chu kì | $`1`$ (góc giữ nguyên nếu không quay) |
| $`G`$ | ma trận đầu vào | đầu vào làm trạng thái thay đổi bao nhiêu | $`\Delta t = 0.002`$ s |
| $`z`$ | phép đo | số đo trực tiếp từ cảm biến | góc tính từ gia tốc kế |
| $`H`$ | ma trận quan sát | phép đo liên hệ với trạng thái thế nào | $`1`$ (đo thẳng góc) |
| $`P`$ | hiệp phương sai sai số | ước lượng hiện tại **không chắc chắn** đến mức nào | bắt đầu từ $`2^2`$ |
| $`Q`$ | nhiễu quá trình | mỗi bước dự đoán làm mất thêm bao nhiêu độ tin cậy | $`(\Delta t \cdot 1)^2`$ |
| $`R`$ | nhiễu đo | phép đo nhiễu đến mức nào | $`3^2`$ |
| $`K`$ | độ lợi Kalman | tỉ lệ tin phép đo, nằm trong khoảng 0 đến 1 | hội tụ về khoảng 0.00067 |

Dấu mũ $`^-`$ (ví dụ $`\hat{x}_k^-`$) là giá trị **sau dự đoán, trước khi hiệu
chỉnh**. Chỉ số $`k`$ là số thứ tự chu kì; firmware chạy 500 chu kì mỗi giây.

### Hai bước của mỗi chu kì

Mỗi chu kì gồm hai bước:

1. **Dự đoán (predict):** dùng mô hình và đầu vào để đoán trạng thái mới. Độ bất
   định P tăng thêm một lượng Q.

```math
\hat{x}_k^- = F \hat{x}_{k-1} + G u_k
\qquad
P_k^- = F P_{k-1} F^\top + Q
```

2. **Hiệu chỉnh (correct):** so với phép đo z. Độ lợi K quyết định tin phép đo đến
   đâu. Sau bước này P giảm.

```math
K_k = P_k^- H^\top \left( H P_k^- H^\top + R \right)^{-1}
```

```math
\hat{x}_k = \hat{x}_k^- + K_k \left( z_k - H \hat{x}_k^- \right)
\qquad
P_k = \left( I - K_k H \right) P_k^-
```

   Cách đọc: $`z_k - H \hat{x}_k^-`$ là **phần lệch** giữa số đo và dự đoán
   (innovation). Ước lượng mới bằng dự đoán cộng thêm một phần $`K`$ của phần lệch.
   Xét hai trường hợp đặc biệt cho dễ hình dung:
   - Nếu $`R \gg P^-`$ (phép đo rất nhiễu) thì $`K \to 0`$: gần như bỏ qua phép
     đo, giữ nguyên dự đoán.
   - Nếu $`R \ll P^-`$ (phép đo rất tin cậy) thì $`K \to 1`$: gần như lấy thẳng
     phép đo.

   Sau khi hiệu chỉnh, $`P`$ giảm đi, vì đã có thêm thông tin từ phép đo.

**Tóm lại:** bước dự đoán làm $`P`$ tăng thêm $`Q`$, bước hiệu chỉnh làm $`P`$
giảm. Hai bước cân bằng nhau thì $`P`$ và $`K`$ hội tụ về hằng số. Điều này được
phân tích ở mục "Liên hệ với complementary filter" bên dưới.

Viết gọn dạng văn bản:

```
Dự đoán:     x⁻ = F x + G u            P⁻ = F P Fᵀ + Q
Hiệu chỉnh:  K  = P⁻ Hᵀ (H P⁻ Hᵀ + R)⁻¹
             x  = x⁻ + K (z − H x⁻)     P  = (I − K H) P⁻
```

Q lớn nghĩa là ít tin mô hình. R lớn nghĩa là ít tin phép đo.

Code tương ứng trong repo: [`firmware/LearnFC/attitude_kf.h`](../firmware/LearnFC/attitude_kf.h)
(Kalman góc) và [`altitude_kf.h`](../firmware/LearnFC/altitude_kf.h) (Kalman độ cao).
Trong firmware gốc là hàm `imu_kalman_1d()` và file `altitude_kf.ino`.

## 1. Kalman 1D cho góc roll/pitch (`imu_kalman_1d`)

Firmware học cách làm này từ tài liệu của Carbon Aeronautics.

| Thành phần | Ý nghĩa | Giá trị |
|---|---|---|
| Trạng thái $`x`$ | góc (độ) | |
| Đầu vào $`u = \omega`$ | tốc độ góc gyro đã trừ bias | |
| $`F,\ G`$ | $`1,\ \Delta t`$ | $`\Delta t = 0.002`$ s |
| $`Q`$ | $`(\Delta t \cdot \sigma_{rate})^2`$ | $`\sigma_{rate} = 1`$ °/s |
| Phép đo $`z`$ | góc tính từ gia tốc kế | |
| $`R`$ | $`\sigma_{meas}^2`$ | $`\sigma_{meas} = 3°`$ |
| $`P_0`$ (ban đầu) | $`2^2`$ | |

Thay $`F = H = 1`$ và $`G = \Delta t`$ vào hai bước tổng quát, mọi ma trận trở
thành số vô hướng:

1. **Dự đoán:** tích phân gyro, độ bất định tăng thêm.

```math
\hat{x}_k^- = \hat{x}_{k-1} + \Delta t \, \omega_k
\qquad
P_k^- = P_{k-1} + \left( \Delta t \, \sigma_{rate} \right)^2
```

2. **Hiệu chỉnh:** kéo về phía góc của gia tốc kế.

```math
K_k = \frac{P_k^-}{P_k^- + \sigma_{meas}^2}
```

```math
\hat{x}_k = \hat{x}_k^- + K_k \left( z_k - \hat{x}_k^- \right)
\qquad
P_k = \left( 1 - K_k \right) P_k^-
```

Mã C tương ứng trong firmware (`state` là $`\hat{x}`$, `variance` là $`P`$,
`gain` là $`K`$):

```c
state    += dt * rate;
variance += dt*dt * 1*1;
gain      = variance / (variance + 3*3);
state    += gain * (measure - state);
variance  = (1 - gain) * variance;
```

### Liên hệ với complementary filter

Q và R là hằng số nên P hội tụ về một giá trị cố định, nghiệm của phương trình
Riccati vô hướng `P⁻² − q P⁻ − q r = 0`:

```math
\left(P^-\right)^2 - q P^- - q r = 0
\quad\Rightarrow\quad
P^- = \frac{q + \sqrt{q^2 + 4qr}}{2},
\qquad
K = \frac{P^-}{P^- + r}
```

Khi đó K cũng không đổi, và bộ lọc trở thành:

```math
\hat{x}_k = (1 - K)\left( \hat{x}_{k-1} + \Delta t \, \omega_k \right) + K z_k
```

```
x_k = (1 − K)·(x_{k−1} + dt·ω) + K·z
```

Đây chính là **complementary filter** với α = 1 − K. Thay số của firmware:
**K ≈ 0.00067**, α ≈ 0.99933, và hằng số thời gian τ = dt(1−K)/K ≈ **3 s**, gần
đúng bằng σ_meas/σ_rate:

```math
\tau = \frac{\Delta t (1 - K)}{K} \approx 3\ \text{s} \approx \frac{\sigma_{meas}}{\sigma_{rate}}
```

Ý nghĩa: với biến thiên nhanh hơn khoảng 3 s, bộ lọc tin
gyro; với biến thiên chậm hơn, bộ lọc tin gia tốc kế.

Bản level_1 dùng hai bộ lọc 1D độc lập cho roll và pitch, không ước lượng yaw.
Hai chế độ ANGLE và ALT HOLD chỉ điều khiển yaw theo tốc độ xoay nên không cần
góc yaw.

## 2. Kalman 2 trạng thái cho độ cao (`altitude_kf.ino`)

Trạng thái gồm độ cao và tốc độ lên xuống. Đầu vào là gia tốc thẳng đứng trong hệ
trái đất, phép đo là độ cao từ baro:

```math
x = \begin{bmatrix} z \\ v_z \end{bmatrix} \ (\text{cm},\ \text{cm/s}),
\qquad
u = a_z \ (\text{cm/s}^2),
\qquad
z_{meas} = h_{baro} \ (\text{cm})
```

Mô hình chuyển động đều có gia tốc:

```math
F = \begin{bmatrix} 1 & \Delta t \\ 0 & 1 \end{bmatrix},
\qquad
G = \begin{bmatrix} \tfrac{1}{2}\Delta t^2 \\ \Delta t \end{bmatrix},
\qquad
H = \begin{bmatrix} 1 & 0 \end{bmatrix}
```

Tức là:

```math
z_k = z_{k-1} + \Delta t \, v_{z,k-1} + \tfrac{1}{2} \Delta t^2 a_{z,k},
\qquad
v_{z,k} = v_{z,k-1} + \Delta t \, a_{z,k}
```

Nhiễu:

```math
Q = G G^\top \sigma_{acc}^2, \quad \sigma_{acc} = 4\ \text{cm/s}^2;
\qquad
R = \sigma_{baro}^2 = 30^2\ \text{cm}^2
```

Viết gọn dạng văn bản:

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
drone đứng yên. Hướng cải tiến là thêm trạng thái thứ ba để ước lượng bias gia tốc,
khi đó vector trạng thái là $`[z,\ v_z,\ b_{acc}]^\top`$.
