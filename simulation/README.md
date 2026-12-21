# Mô phỏng Python

## Mục đích

Thư mục này dùng để **kiểm chứng bằng số liệu các thuật toán trong firmware
`KyThuatUAV_FC_level_1`** khi chưa bay thử drone thật.

Đọc code chỉ cho biết firmware *dùng* bộ lọc Kalman và PID. Nhưng còn những câu hỏi
mà đọc code không trả lời được:

- Kalman tốt hơn cách đơn giản (chỉ dùng gyro, hoặc chỉ dùng gia tốc kế) bao nhiêu?
- Bộ hệ số PID trong code làm drone phản ứng nhanh hay chậm, có bị dao động không?
- Nếu đổi hoặc bỏ một tham số thì chuyện gì xảy ra?

Mô phỏng trả lời các câu hỏi này bằng con số và đồ thị.

## Cách làm

Cả ba mô phỏng đều làm theo cùng một quy trình 3 bước:

```mermaid
flowchart LR
    A["1. Tạo drone ảo<br/>chuyển động biết trước<br/>(đáp án)"] --> B["2. Giả lập cảm biến<br/>sinh số đo có nhiễu,<br/>sai lệch như thật"]
    B --> C["3. Chạy thuật toán<br/>của firmware"]
    C --> D["So kết quả<br/>với đáp án"]
    A -.-> D
```

1. **Tạo drone ảo có đáp án.** Mình tự quy định drone chuyển động thế nào. Ví dụ:
   đứng yên 5 giây, nghiêng 10°, rồi nghiêng −15°. Đây là **giá trị thật**.
2. **Giả lập cảm biến.** Từ giá trị thật, mình tính ra số đo của gyro, gia tốc kế,
   baro, rồi cộng thêm nhiễu và sai lệch. Mức nhiễu lấy theo datasheet ICM-20602 và
   BMP388.
3. **Chạy đúng thuật toán của firmware.** Các hàm C++ của firmware được viết lại bằng
   Python trong file `fc_algorithms.py`, giữ nguyên công thức và hệ số. Đưa số đo giả
   lập vào, lấy kết quả ra, rồi so với giá trị thật để biết **sai bao nhiêu**.

Điểm mạnh của cách này: trên drone thật không bao giờ biết chính xác góc thật hay
độ cao thật, nên không đo được sai số. Trong mô phỏng thì biết, nên so sánh được.

### Các chỉ số dùng để đánh giá

| Chỉ số | Ý nghĩa | Tốt khi |
|---|---|---|
| **RMSE** (sai số căn quân phương) | sai lệch trung bình giữa giá trị ước lượng và giá trị thật | càng nhỏ càng tốt |
| **Vọt lố** (overshoot) | khi ra lệnh nghiêng 10°, drone vượt quá 10° bao nhiêu phần trăm | nhỏ, không dao động |
| **Thời gian xác lập** | sau bao lâu drone ổn định quanh giá trị mong muốn (sai không quá 5 %) | càng ngắn càng tốt |

## Các file

| File | Nội dung |
|---|---|
| `fc_algorithms.py` | thuật toán của firmware viết lại bằng Python: Kalman 1D, Kalman độ cao, PID. Mỗi hàm ghi rõ ứng với hàm nào trong code C++ gốc |
| `sim_kalman_angle.py` | mô phỏng 1: ước lượng góc nghiêng |
| `sim_kalman_altitude.py` | mô phỏng 2: ước lượng độ cao |
| `sim_pid_cascade.py` | mô phỏng 3: điều khiển góc bằng PID xếp tầng |
| `figures/` | ảnh kết quả, được tạo khi chạy các file trên |

---

## Mô phỏng 1: Kalman ước lượng góc nghiêng

**Câu hỏi:** vì sao firmware phải dùng bộ lọc Kalman, mà không dùng riêng gyro hoặc
riêng gia tốc kế để tính góc?

**Kịch bản:** drone (gắn trên giá thử một trục) đứng yên, nghiêng 10°, nghiêng −15°,
lắc qua lại ±12°, cuối cùng chịu một gia tốc ngang 0.15 g trong 3 giây (giống lúc bị
gió đẩy). Tổng thời gian 46 giây.

**So sánh ba cách tính góc:**
1. Chỉ dùng gia tốc kế
2. Chỉ cộng dồn (tích phân) gyro
3. Bộ lọc Kalman 1D của firmware

![So sánh ba cách ước lượng góc](figures/kalman_angle_compare.png)

**Cách đọc hình:** đường nét đứt đen là góc thật. Đường càng bám sát nét đứt thì
càng tốt. Hình dưới là sai số, càng gần 0 càng tốt.

**Kết quả:**

| Cách tính | RMSE | Nhận xét |
|---|---|---|
| Chỉ gia tốc kế | 6.12° | không trôi, nhưng rất nhiễu (đường xám) và sai hẳn khi có gia tốc ngang |
| Chỉ gyro | 8.87° | mượt, nhưng trôi dần: sau 46 giây lệch tới 15.9° |
| **Kalman 1D** | **1.78°** | vừa mượt vừa không trôi |

**Kết luận:** gyro và gia tốc kế mỗi loại sai theo một kiểu. Kalman lấy phần tốt của
cả hai, nên sai số nhỏ hơn khoảng 3–5 lần.

**Thí nghiệm thêm: thay đổi mức tin gia tốc kế.** Tham số $`\sigma_{meas}`$ trong
firmware (bằng 3°) quyết định bộ lọc tin gia tốc kế đến mức nào. Mình thử 3 giá trị:

![Ảnh hưởng của sigma_meas](figures/kalman_angle_sigma_sweep.png)

| $`\sigma_{meas}`$ | RMSE | Nhận xét |
|---|---|---|
| 0.5° (tin gia tốc kế nhiều) | 2.02° | bị sai theo gia tốc ngang (tới 8.8°) |
| **3° (giá trị của firmware)** | **1.78°** | cân bằng tốt nhất |
| 15° (ít tin gia tốc kế) | 3.47° | trôi theo sai lệch của gyro |

Ngoài ra, khi chạy đủ lâu, bộ lọc Kalman này hoạt động giống hệt một bộ lọc bù
(complementary filter) có hằng số thời gian khoảng 3 giây. Hình
`kalman_angle_gain.png` cho thấy độ lợi Kalman hội tụ về hằng số. Chi tiết xem
[notes/04-kalman.md](../notes/04-kalman.md).

---

## Mô phỏng 2: Kalman ước lượng độ cao

**Câu hỏi:** baro BMP388 đo độ cao bị nhiễu khoảng 10 cm. Làm sao firmware có được độ
cao và tốc độ lên xuống đủ mượt để giữ độ cao (chế độ ALT HOLD)?

**Kịch bản:** drone đứng yên, bay lên 2 m với tốc độ 50 cm/s, giữ độ cao, rồi hạ
xuống 1 m. Baro cho số đo 50 lần/giây, gia tốc kế 500 lần/giây.

**So sánh:** số đo baro thô với kết quả bộ lọc Kalman độ cao của firmware.

![Ước lượng độ cao và tốc độ lên xuống](figures/kalman_altitude.png)

**Cách đọc hình:** hình trên là độ cao, hình dưới là tốc độ lên xuống. Đường xám là
dùng baro trực tiếp, đường xanh là Kalman, nét đứt đen là giá trị thật.

**Kết quả:**

| | Sai số độ cao (RMSE) | Sai số tốc độ lên xuống (RMSE) |
|---|---|---|
| Baro thô / lấy đạo hàm baro | 10.2 cm | 496 cm/s (không dùng được) |
| **Kalman của firmware** | **4.0 cm** | **2.2 cm/s** |

**Kết luận:** Kalman giảm sai số độ cao khoảng 2.5 lần. Quan trọng hơn, nó cho ra tốc
độ lên xuống đủ chính xác để PID giữ độ cao dùng được. Lấy đạo hàm baro thì không thể.

**Thí nghiệm thêm 1: kiểm chứng ghi chú của tác giả.** Trong file `altitude_kf.ino`,
tác giả giải thích vì sao bước hiệu chỉnh chạy ở mọi vòng 500 Hz, chứ không chỉ khi
baro có số đo mới (50 Hz). Mô phỏng cho kết quả khớp với giải thích đó:

| Cấu hình | Sai số độ cao | Sai số tốc độ |
|---|---|---|
| Hiệu chỉnh 500 lần/giây (firmware) | 4.0 cm | 2.2 cm/s |
| Hiệu chỉnh 50 lần/giây, giữ nguyên tham số | 9.3 cm (kém hơn rõ) | 3.0 cm/s |
| Hiệu chỉnh 50 lần/giây, tăng $`\sigma_{acc}`$ lên 3 lần như tác giả gợi ý | 4.2 cm | 2.2 cm/s |

Ảnh: `kalman_altitude_correct_rate.png`.

**Thí nghiệm thêm 2: gia tốc kế bị lệch.** Khi gia tốc kế có sai lệch nhỏ chưa hiệu
chỉnh, tốc độ lên xuống ước lượng bị lệch theo:

| Sai lệch gia tốc kế | Tốc độ lên xuống bị lệch (khi đứng yên) |
|---|---|
| 0 | 0.4 cm/s |
| 0.005 g | 19 cm/s |
| 0.02 g | 76 cm/s |

Ảnh: `kalman_altitude_acc_bias.png`. Điều này cho thấy bước hiệu chỉnh gia tốc kế
(`ACC_OFFSET_*` trong firmware) rất quan trọng cho chế độ giữ độ cao.

---

## Mô phỏng 3: PID xếp tầng điều khiển góc

**Câu hỏi:** với bộ hệ số PID trong firmware, drone phản ứng thế nào khi ra lệnh
nghiêng? Mỗi khâu P, I, D đóng vai trò gì?

**Kịch bản:** mô phỏng một trục roll của drone (giống drone gắn trên giá thử chỉ
nghiêng được sang trái hoặc phải). Mô hình gồm quán tính của khung, độ trễ của động
cơ, bộ lọc 5 Hz của gyro và bộ lọc Kalman góc. Ở giây 0.5, ra lệnh nghiêng 10°.

![Đáp ứng với hệ số của firmware](figures/pid_step_firmware.png)

**Cách đọc hình:** hình trên là góc (nét đứt là góc mong muốn, xanh là góc thật),
hình giữa là tốc độ góc, hình dưới là lệnh gửi ra motor.

**Kết quả với hệ số của firmware:** vọt lố chỉ 0.5 %, ổn định sau khoảng 0.58 giây.
Drone nghiêng đúng 10° mà không dao động.

**Thử thay đổi từng khâu:**

| Thí nghiệm | Kết quả | Ý nghĩa |
|---|---|---|
| Giảm $`K_p`$ tầng rate (0.5 → 0.2) | vọt lố 5.4 %, ổn định chậm hơn (0.92 s) | P quá nhỏ thì phản ứng yếu |
| Bỏ khâu I ($`K_i = 0`$) khi trọng tâm lệch | góc lệch 2.2° mãi không về 0 | I cần để khử sai lệch kéo dài |
| Bỏ khâu D ($`K_d = 0`$) | **dao động mất kiểm soát**, lắc ±60° | D cần để dập dao động |

![Ảnh hưởng của Kd](figures/pid_kd_sweep.png)

**Vì sao bỏ khâu D thì mất ổn định?** Firmware lọc gyro ở 5 Hz, khiến tín hiệu gyro
bị trễ khoảng 30 ms. Cộng thêm trễ của động cơ, bộ điều khiển luôn phản ứng hơi
muộn nên dễ bị lắc. Khâu D phản ứng theo xu hướng thay đổi, bù lại phần trễ đó.

Ảnh khác: `pid_kp_sweep.png`, `pid_integral_disturbance.png`.

---

## Giới hạn của mô phỏng

Các thông số dưới đây là **giả thiết hoặc ước lượng**, chưa đo trên drone thật:

- **Nhiễu cảm biến:** lấy theo datasheet, cộng thêm phần rung của động cơ do mình
  ước lượng.
- **Thông số khung:** quán tính, lực đẩy motor, độ trễ motor. Đây là các giá trị điển
  hình của khung 5 inch, không đo từ drone của mình.
- **Chỉ mô phỏng một trục:** không mô phỏng đủ 3 chiều, gió thật hay va chạm.

Vì vậy, kết quả dùng để hiểu **xu hướng** và **vai trò của từng thành phần**, không
dùng để chọn hệ số cho lần bay thật. Muốn có số liệu chính xác thì cần đo trên phần
cứng thật.

## Cách chạy

```bash
cd simulation
pip install -r requirements.txt
python sim_kalman_angle.py
python sim_kalman_altitude.py
python sim_pid_cascade.py
```

Kết quả in ra màn hình, ảnh lưu vào `figures/`. Mỗi lần chạy đều cho cùng một kết
quả vì số ngẫu nhiên dùng seed cố định.
