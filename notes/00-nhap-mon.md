# 00. Nhập môn: drone 4 cánh bay như thế nào

Note này dành cho người mới, chưa biết gì về drone. Đọc xong sẽ hiểu drone 4 cánh
điều khiển bằng cách nào, vì sao cần bộ điều khiển bay, và các note còn lại nói về
phần nào. Gặp từ lạ thì tra ở [thuat-ngu.md](thuat-ngu.md).

Các note phân tích firmware gốc [ESP32_FC](https://github.com/KyThuatUAV/ESP32_FC)
nên hay nhắc tên file của nó (ví dụ `imu_icm20602.ino`). Repo này không chứa firmware
gốc. Muốn xem code thì mở file tương ứng trong [`firmware/LearnFC/`](../firmware/LearnFC/);
bảng đối chiếu đầy đủ ở đầu [01-kien-truc-fc.md](01-kien-truc-fc.md).

## Cần biết trước

- **Lập trình:** C/C++ cơ bản để đọc firmware, Python cơ bản để chạy mô phỏng.
- **Toán:** lượng giác (sin, cos, arctan), đạo hàm và tích phân ở mức hiểu ý nghĩa,
  trung bình và phương sai.
- **Điện tử:** biết GPIO là gì; biết SPI, I2C, UART là các cách vi điều khiển nói
  chuyện với thiết bị khác (chi tiết ở [06-giao-tiep.md](06-giao-tiep.md)).

## Drone 4 cánh bay được nhờ đâu

Quadcopter có 4 motor, mỗi motor quay một cánh quạt và tạo ra một **lực nâng** hướng
lên. Motor quay càng nhanh thì lực nâng càng lớn. Drone không có cánh lái hay bánh
lái nào: mọi chuyển động đều có được bằng cách **thay đổi tốc độ của từng motor**.

Hai motor quay theo một chiều, hai motor còn lại quay chiều ngược lại. Mỗi cánh quạt khi
quay sẽ đẩy thân drone xoay theo chiều ngược với nó (mômen phản lực). Hai cặp quay
ngược chiều nhau thì các mômen này triệt tiêu, nhờ vậy drone không tự xoay vòng.

Nhìn từ trên xuống, mũi drone hướng lên trên:

|  | Bên trái | Bên phải |
|---|---|---|
| **Phía trước** | M3, quay chiều B | M1, quay chiều A |
| **Phía sau** | M2, quay chiều A | M4, quay chiều B |

Hai motor nằm chéo nhau thì quay cùng chiều: M1 và M2 quay chiều A, M3 và M4 quay
chiều B.

Sơ đồ đúng của khung trong dự án (chân ESP32 của từng motor) có ở
[01-kien-truc-fc.md](01-kien-truc-fc.md).

## Bốn cách điều khiển

| Muốn | Làm gì với 4 motor | Tên gọi |
|---|---|---|
| Bay lên / hạ xuống | tăng / giảm đều cả 4 motor | ga (throttle) |
| Nghiêng sang phải | bên trái quay nhanh hơn, bên phải chậm hơn | roll |
| Chúi mũi (bay về trước) | phía sau quay nhanh hơn, phía trước chậm hơn | pitch |
| Xoay đầu tại chỗ | một cặp chéo nhanh hơn, cặp chéo kia chậm hơn | yaw |

Ba trục xoay:

- **Roll:** xoay quanh trục dọc thân (trục mũi–đuôi), drone nghiêng trái hoặc phải.
- **Pitch:** xoay quanh trục ngang (trục trái–phải), drone chúi mũi hoặc ngóc mũi.
- **Yaw:** xoay quanh trục thẳng đứng, drone quay đầu.

Drone muốn bay ngang thì phải **nghiêng**: khi nghiêng, lực nâng nghiêng theo và có
một phần đẩy drone đi ngang. Vì vậy điều khiển góc nghiêng chính là điều khiển hướng
bay.

## Vì sao cần bộ điều khiển bay

Quadcopter **tự nó không ổn định**. Chỉ cần một motor hơi yếu hơn, hoặc một cơn gió
nhẹ, drone sẽ nghiêng dần rồi lật. Con người không thể chỉnh tốc độ 4 motor hàng trăm
lần mỗi giây, nên cần một máy tính nhỏ trên drone làm việc đó: **bộ điều khiển bay**
(flight controller, FC).

Người lái chỉ ra lệnh ở mức cao, ví dụ "nghiêng phải 10°" hay "giữ độ cao". FC tự lo
phần còn lại.

## Một vòng điều khiển

FC trong dự án này lặp lại vòng sau **500 lần mỗi giây**:

```mermaid
flowchart LR
    A["1. Đo<br/>gyro, gia tốc kế, baro"] --> B["2. Ước lượng<br/>Kalman: đang nghiêng<br/>bao nhiêu, cao bao nhiêu"]
    B --> C["3. So sánh<br/>với lệnh từ<br/>tay điều khiển"]
    C --> D["4. Điều khiển<br/>PID: cần chỉnh<br/>bao nhiêu"]
    D --> E["5. Xuất<br/>mixer: tốc độ<br/>từng motor"]
    E -.->|"lặp lại sau 2 ms"| A
```

| Bước | Vì sao cần | Đọc ở |
|---|---|---|
| 1. Đo | gyro đo tốc độ xoay, gia tốc kế đo hướng trọng lực, baro đo áp suất | [02-icm20602.md](02-icm20602.md), [03-bmp388.md](03-bmp388.md) |
| 2. Ước lượng | không cảm biến nào cho ngay góc nghiêng hay độ cao chính xác: gyro bị trôi, gia tốc kế bị nhiễu khi rung, baro nhiễu vài cm. Bộ lọc Kalman trộn chúng lại | [04-kalman.md](04-kalman.md) |
| 3–4. Điều khiển | PID tính lệnh chỉnh dựa trên độ lệch hiện tại, tổng độ lệch quá khứ và xu hướng thay đổi | [05-pid.md](05-pid.md) |
| 5. Xuất | mixer đổi lệnh ga, roll, pitch, yaw thành 4 lệnh motor | [01-kien-truc-fc.md](01-kien-truc-fc.md) |

Ngoài vòng chính còn có: đọc tay điều khiển, arm/disarm (cho phép hay không cho
motor quay), các chế độ bay, và tự hạ cánh khi mất sóng. Phần này cũng ở
[01-kien-truc-fc.md](01-kien-truc-fc.md).

## Lộ trình đọc gợi ý

1. **00-nhap-mon.md** (note này).
2. [02-icm20602.md](02-icm20602.md) và [03-bmp388.md](03-bmp388.md): cảm biến đo được gì, sai ở đâu.
3. [04-kalman.md](04-kalman.md): trộn số đo để ra góc và độ cao.
4. [05-pid.md](05-pid.md): từ sai lệch ra lệnh điều khiển.
5. [`simulation/`](../simulation/README.md): chạy 3 mô phỏng để **thấy** Kalman và
   PID hoạt động. Đây là phần dễ "có cảm giác" nhất, nên chạy thử sớm.
6. [01-kien-truc-fc.md](01-kien-truc-fc.md): ghép tất cả thành một firmware chạy trên
   ESP32 (FreeRTOS, vòng 500 Hz, mixer, chế độ bay).
7. [06-giao-tiep.md](06-giao-tiep.md): SPI, I2C, SBUS, PWM.
8. [`firmware/`](../firmware/README.md): đọc firmware LearnFC, mỗi file đều trỏ ngược
   về note giải thích nó. Phần cứng và cách nối dây ở
   [firmware/PHAN-CUNG.md](../firmware/PHAN-CUNG.md).
