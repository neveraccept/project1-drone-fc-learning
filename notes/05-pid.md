# 05. Điều khiển PID xếp tầng

Nguồn: `pid.ino`, `control_task.ino` của firmware gốc. Firmware học cấu trúc xếp tầng
từ tài liệu của Carbon Aeronautics. Code tương ứng trong repo:
[`firmware/LearnFC/pid.h`](../firmware/LearnFC/pid.h) và hàm `control_task` trong
[`LearnFC.ino`](../firmware/LearnFC/LearnFC.ino).

PID là bộ điều khiển phản hồi. Ở mỗi chu kì, bộ điều khiển so **giá trị mong muốn**
với **giá trị đo được**, rồi tính tín hiệu điều khiển để kéo sai lệch về 0. Tín hiệu
này là tổng của ba khâu, mỗi khâu nhìn sai số theo một cách khác nhau:

- **P (tỉ lệ):** nhìn sai số **hiện tại**.
- **I (tích phân):** nhìn tổng sai số **trong quá khứ**.
- **D (vi phân):** nhìn xu hướng thay đổi, tức là "dự đoán" sai số **sắp tới**.

### Ý nghĩa các ký hiệu

| Ký hiệu | Tên | Ý nghĩa | Ví dụ ở tầng rate trục roll |
|---|---|---|---|
| $`r`$ | giá trị mong muốn (setpoint) | muốn hệ đạt tới đâu | tốc độ góc mong muốn (°/s) |
| $`y`$ | giá trị đo | hệ đang ở đâu | tốc độ góc từ gyro (°/s) |
| $`e = r - y`$ | sai số | còn cách mục tiêu bao xa | |
| $`u`$ | tín hiệu điều khiển | lệnh gửi xuống cơ cấu chấp hành | `u_roll`, đơn vị ESC, đưa vào mixer |
| $`K_p,\ K_i,\ K_d`$ | hệ số P, I, D | trọng số của từng khâu | $`0.5,\ 1.4,\ 0.03`$ |
| $`\Delta t`$ | chu kì điều khiển | thời gian giữa hai lần tính | $`0.002`$ s (500 Hz) |
| $`I_{lim}`$ | giới hạn khâu I | chống bão hoà tích phân | $`200`$ |
| $`U_{lim}`$ | giới hạn đầu ra | chặn lệnh quá lớn | $`400`$ |
| $`k`$ | số thứ tự chu kì | | |

### PID liên tục

Trong lý thuyết điều khiển, PID được viết ở dạng liên tục theo thời gian:

```math
u(t) = K_p \, e(t) + K_i \int_0^t e(\tau) \, d\tau + K_d \, \frac{de(t)}{dt}
```

Vi điều khiển chỉ tính được ở các thời điểm rời rạc, cách nhau $`\Delta t`$. Vì vậy
tích phân và đạo hàm phải được xấp xỉ, như ở mục dưới.

## PID rời rạc trong firmware

Mỗi chu kì, hàm `pid_step()` làm 5 bước:

1. **Tính sai số:** giá trị mong muốn trừ giá trị đo.

```math
e_k = r_k - y_k
```

2. **Khâu P:** tỉ lệ với sai số hiện tại.

```math
P_k = K_p \, e_k
```

3. **Khâu I:** cộng dồn theo **quy tắc hình thang** (lấy trung bình sai số của hai
   chu kì liên tiếp), rồi kẹp trong $`[-I_{lim},\ I_{lim}]`$ để chống bão hoà tích
   phân (anti-windup).

```math
I_k = \mathrm{sat}_{\pm I_{lim}} \left( I_{k-1} + K_i \, \frac{e_k + e_{k-1}}{2} \, \Delta t \right)
```

4. **Khâu D:** xấp xỉ đạo hàm bằng **sai phân lùi**.

```math
D_k = K_d \, \frac{e_k - e_{k-1}}{\Delta t}
```

5. **Tổng hợp:** cộng ba khâu rồi kẹp đầu ra.

```math
u_k = \mathrm{sat}_{\pm U_{lim}} \left( P_k + I_k + D_k \right)
```

trong đó $`\mathrm{sat}_{\pm L}(x)`$ là phép kẹp $`x`$ vào đoạn $`[-L,\ L]`$:

```math
\mathrm{sat}_{\pm L}(x) =
\begin{cases}
-L & \text{nếu } x < -L \\
x  & \text{nếu } -L \le x \le L \\
L  & \text{nếu } x > L
\end{cases}
```

Viết gọn dạng văn bản:

```
e_k  = setpoint − đo được
P    = Kp · e_k
I_k  = I_{k−1} + Ki · (e_k + e_{k−1}) · dt / 2      tích phân hình thang
I_k  = kẹp trong [−I_lim, I_lim]                    chống bão hoà tích phân (anti-windup)
D    = Kd · (e_k − e_{k−1}) / dt                    vi phân sai phân lùi
u    = kẹp(P + I + D, ±U_lim)
```

Mã C tương ứng trong firmware (`st.integral` là $`I`$, `st.prev_error` là $`e_{k-1}`$):

```c
float p_term = kp * error;

st.integral += ki * (error + st.prev_error) * DT_CTRL / 2.0f;
if      (st.integral >  i_limit) st.integral =  i_limit;
else if (st.integral < -i_limit) st.integral = -i_limit;

float d_term = kd * (error - st.prev_error) / DT_CTRL;

float u = p_term + st.integral + d_term;
if      (u >  u_limit) u =  u_limit;
else if (u < -u_limit) u = -u_limit;

st.prev_error = error;
```

### Vai trò của từng khâu

- **P** phản ứng theo sai số hiện tại. Kp lớn thì phản ứng nhanh, nhưng quá lớn sẽ
  dao động.
- **I** cộng dồn sai số để khử sai số tĩnh, ví dụ khi trọng tâm lệch hoặc một motor
  yếu hơn các motor khác. Khi hệ đã đứng yên ở đúng mục tiêu ($`e = 0`$), khâu P và D
  đều bằng 0, chỉ còn khâu I giữ lại đúng lượng $`u`$ cần để bù nhiễu.
- **D** phản ứng theo tốc độ thay đổi của sai số, giúp hệ tắt dao động.

**Vì sao cần anti-windup:** khi drone còn nằm dưới đất hoặc motor đã chạy tối đa, sai
số không giảm được, nên khâu I cứ tăng mãi. Khi trạng thái đó kết thúc, khâu I quá
lớn sẽ làm drone vọt lố mạnh. Kẹp $`I`$ trong $`\pm I_{lim}`$ ngăn chuyện này.

## Cấu trúc xếp tầng (cascade)

Hai bộ PID nối tiếp nhau: đầu ra của tầng ngoài là giá trị mong muốn của tầng trong.

```math
\underbrace{\omega_{sp} = \mathrm{PID}_{tilt}\left( \phi_{sp} - \hat{\phi} \right)}_{\text{tầng ngoài: góc}}
\qquad\longrightarrow\qquad
\underbrace{u_{roll} = \mathrm{PID}_{rate}\left( \omega_{sp} - \omega_{gyro} \right)}_{\text{tầng trong: tốc độ góc}}
```

với $`\phi_{sp}`$ là góc mong muốn từ tay điều khiển, $`\hat{\phi}`$ là góc ước lượng
bằng Kalman, $`\omega_{gyro}`$ là tốc độ góc đo bằng gyro.

Tầng ngoài chỉ có khâu P, nên có thể viết gọn:

```math
\omega_{sp} = K_{p,tilt} \left( \phi_{sp} - \hat{\phi} \right), \qquad K_{p,tilt} = 10
```

```mermaid
flowchart LR
    SP["Góc mong muốn<br/>(tay điều khiển)"] --> T["PID góc<br/>(tầng ngoài)"]
    T -->|"tốc độ góc mong muốn"| R["PID tốc độ góc<br/>(tầng trong)"]
    R -->|"u_roll"| M["Mixer"]
    K["Góc từ Kalman"] --> T
    G["Gyro (°/s)"] --> R
```

| Tầng | $`K_p`$ | $`K_i`$ | $`K_d`$ | $`I_{lim}`$ | $`U_{lim}`$ |
|---|---|---|---|---|---|
| Ngoài: góc roll/pitch (tilt) | 10 | 0 | 0 | 200 | 400 |
| Trong: tốc độ góc roll/pitch (rate) | 0.5 | 1.4 | 0.03 | 200 | 400 |
| Yaw: chỉ có tầng rate | 1 | 10 | 0 | 100 | 100 |

- **Tầng ngoài (tilt):** chỉ có P, Kp = 10. Sai số 1° sinh ra lệnh 10 °/s.
- **Tầng trong (rate):** Kp = 0.5, Ki = 1.4, Kd = 0.03. Tầng này phải nhanh hơn tầng
  ngoài nhiều lần.
- **Yaw:** chỉ có tầng rate, Kp = 1, Ki = 10.

**Vì sao dùng xếp tầng:** tầng trong dùng gyro, vừa nhanh vừa ít trễ, nên dập được
nhiễu và rung trước khi chúng kịp làm lệch góc. Tầng ngoài chỉ cần lo đưa góc về
đúng giá trị. Mỗi tầng cũng dễ chỉnh riêng: chỉnh tầng rate trước, sau đó mới chỉnh
tầng angle.

## PID tốc độ lên xuống (ALT HOLD)

Cần ga không điều khiển ga trực tiếp mà đặt **tốc độ lên xuống** mong muốn
$`v_{z,sp}`$, tối đa ±100 cm/s. Cần ga ở giữa nghĩa là giữ nguyên độ cao. Sai số là
hiệu giữa tốc độ mong muốn và tốc độ ước lượng từ Kalman độ cao:

```math
e_k = v_{z,sp} - \hat{v}_{z,k}
```

`pid_step_climb` khác PID thường ở hai điểm:

1. **Khâu P bị kẹp riêng** trong ±200, để một cú nhiễu baro không đẩy ga vọt lên.

```math
P_k = \mathrm{sat}_{\pm 200} \left( K_p \, e_k \right), \qquad K_p = 3
```

2. **Khâu I không được âm** và tối đa 700. Khâu I gánh phần **ga treo máy** (hover
   throttle), tức lượng ga cần để drone lơ lửng.

```math
I_k = \mathrm{sat}_{[0,\ 700]} \left( I_{k-1} + K_i \, \frac{e_k + e_{k-1}}{2} \, \Delta t \right), \qquad K_i = 15
```

Ga đưa ra ESC:

```math
T_k = \text{ESC\_IDLE} + P_k + I_k + D_k, \qquad \text{ESC\_IDLE} = 800,\ K_d = 0
```

Viết gọn dạng văn bản:

```
P    = kẹp(Kp · e_k, ±200)
I_k  = kẹp(I_{k−1} + Ki · (e_k + e_{k−1}) · dt / 2, [0, 700])
ga   = ESC_IDLE + P + I
```

## Các chi tiết an toàn

- `pid_reset_all()`: xoá khâu I khi disarm, $`I \leftarrow 0`$.
- `pid_bleed_integrators()`: khi đã arm nhưng ga thấp (drone còn nằm dưới đất), khâu
  I bị giảm 10 % mỗi vòng. Mục đích là để I không tích luỹ trong lúc chưa cất cánh,
  tránh drone bị lật ngay khi vừa nhấc lên.

```math
I_k \leftarrow 0.9 \, I_k
```

  Ở 500 Hz, sau khoảng 0.1 s (50 vòng) khâu I chỉ còn $`0.9^{50} \approx 0.5\,\%`$
  giá trị ban đầu.

- Setpoint từ cần gạt được lọc mượt (hệ số 0.05, khoảng 40 ms), để khâu D không bị
  "giật" khi cần gạt thay đổi đột ngột. Đây là bộ lọc thông thấp bậc 1:

```math
r_k = (1 - a) \, r_{k-1} + a \, r_{cmd,k}, \qquad a = 0.05
```

```math
\tau = \frac{\Delta t \, (1 - a)}{a} = \frac{0.002 \cdot 0.95}{0.05} \approx 38\ \text{ms}
```

## Kết quả mô phỏng 3 (tóm tắt)

| Thí nghiệm | Kết quả |
|---|---|
| Hệ số firmware, bậc thang 10° | vọt lố 0.5 %, xác lập 0.58 s |
| Kp_rate nhỏ (0.2) | vọt lố 5.4 %, xác lập 0.92 s |
| Ki_rate = 0, có mômen nhiễu | lệch 2.2° mãi không về 0 |
| Kd_rate = 0 | **mất ổn định**, dao động khoảng ±60° |

Kd = 0 làm hệ mất ổn định vì gyro đi qua DLPF 5 Hz (trễ khoảng 30 ms), cộng thêm trễ
của động cơ. Khâu D bù lại phần trễ pha này. Nếu tăng băng thông DLPF lên, có thể
giảm Kd, nhưng phải chấp nhận nhiễu nhiều hơn. Chi tiết xem
[`simulation/README.md`](../simulation/README.md).
