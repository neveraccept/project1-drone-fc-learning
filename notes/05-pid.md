# 05. Điều khiển PID xếp tầng

Nguồn: `pid.ino`, `control_task.ino`. Firmware học cấu trúc xếp tầng từ tài liệu của
Carbon Aeronautics.

## PID rời rạc trong firmware

```math
e_k = r_k - y_k \qquad (\text{giá trị mong muốn} - \text{giá trị đo})
```

```math
P_k = K_p \, e_k
```

```math
I_k = \operatorname{sat}_{\pm I_{lim}} \left( I_{k-1} + K_i \, \frac{e_k + e_{k-1}}{2} \, \Delta t \right)
\qquad \text{(tích phân hình thang, chống bão hoà)}
```

```math
D_k = K_d \, \frac{e_k - e_{k-1}}{\Delta t}
\qquad \text{(vi phân sai phân lùi)}
```

```math
u_k = \operatorname{sat}_{\pm U_{lim}} \left( P_k + I_k + D_k \right)
```

trong đó $`\operatorname{sat}_{\pm L}(x)`$ là phép kẹp $`x`$ vào đoạn $`[-L,\ L]`$.

- **P** phản ứng theo sai số hiện tại. Kp lớn thì phản ứng nhanh, nhưng quá lớn sẽ
  dao động.
- **I** cộng dồn sai số để khử sai số tĩnh, ví dụ khi trọng tâm lệch hoặc một motor
  yếu hơn các motor khác.
- **D** phản ứng theo tốc độ thay đổi của sai số, giúp hệ tắt dao động.

## Cấu trúc xếp tầng (cascade)

```
góc mong muốn ─► [PID góc] ─► tốc độ góc mong muốn ─► [PID tốc độ góc] ─► u_roll ─► mixer
                    ▲                                         ▲
               góc (Kalman)                              gyro (°/s)
```

- **Tầng ngoài (tilt):** chỉ có P, Kp = 10. Sai số 1° sinh ra lệnh 10 °/s.
- **Tầng trong (rate):** Kp = 0.5, Ki = 1.4, Kd = 0.03. Tầng này phải nhanh hơn tầng
  ngoài nhiều lần.
- **Yaw:** chỉ có tầng rate, Kp = 1, Ki = 10.

**Vì sao dùng xếp tầng:** tầng trong dùng gyro, vừa nhanh vừa ít trễ, nên dập được
nhiễu và rung trước khi chúng kịp làm lệch góc. Tầng ngoài chỉ cần lo đưa góc về
đúng giá trị. Mỗi tầng cũng dễ chỉnh riêng: chỉnh tầng rate trước, sau đó mới chỉnh
tầng angle.

## PID tốc độ lên xuống (ALT HOLD)

`pid_step_climb` khác PID thường ở hai điểm:
- Khâu P bị kẹp trong ±200, để một cú nhiễu baro không đẩy ga vọt lên.
- Khâu I **không được âm** và tối đa 700. Khâu I gánh phần **ga treo máy** (hover
  throttle), nên ga đầu ra bằng `ESC_IDLE + P + I`.

Cần ga không điều khiển ga trực tiếp mà đặt **tốc độ lên xuống** mong muốn, tối đa
±100 cm/s. Cần ga ở giữa nghĩa là giữ nguyên độ cao.

## Các chi tiết an toàn

- `pid_reset_all()`: xoá khâu I khi disarm.
- `pid_bleed_integrators()`: khi đã arm nhưng ga thấp (drone còn nằm dưới đất), khâu
  I bị giảm 10 % mỗi vòng. Mục đích là để I không tích luỹ trong lúc chưa cất cánh,
  tránh drone bị lật ngay khi vừa nhấc lên.
- Setpoint từ cần gạt được lọc mượt (hệ số 0.05, khoảng 40 ms), để khâu D không bị
  "giật" khi cần gạt thay đổi đột ngột.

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
