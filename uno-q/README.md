# Arduino UNO Q: định hướng phát triển cho Project 2

Thư mục này ghi lại định hướng dùng **Arduino UNO Q** trong giai đoạn tiếp theo của
dự án drone (học phần Project 2), và là nơi lưu code thử nghiệm trên UNO Q.

## Phân chia vai trò

- **ESP32** làm bộ điều khiển bay (flight controller), dựa trên firmware ESP32_FC
  đã tìm hiểu ở Project 1.
- **UNO Q** được dùng cho hướng ứng dụng AI trên drone ở Project 2.

## Vì sao UNO Q phù hợp với hướng AI

UNO Q có hai bộ xử lý trên cùng một board:

| Bộ xử lý | Đặc điểm | Vai trò dự kiến |
|---|---|---|
| MPU Qualcomm QRB2210 | chạy Debian Linux, dùng được Python và các thư viện AI/thị giác máy tính | xử lý ảnh từ camera, chạy mô hình AI, ra quyết định mức cao |
| MCU STM32U585 | chạy sketch Arduino trên Zephyr, thời gian thực | giao tiếp với ESP32, đọc cảm biến phụ |

Như vậy, có thể chia việc như sau: **ESP32 lo "giữ cho drone bay ổn định"**, còn
**UNO Q lo "quyết định drone nên làm gì"**. Đây là kiến trúc *companion computer*
(máy tính đồng hành) thường gặp trên drone thật: bộ điều khiển bay và máy tính xử lý
AI là hai thiết bị riêng.

## Kiến trúc dự kiến

```
 Camera ──► UNO Q (Linux: AI, thị giác máy tính)
                │
                │  UART: lệnh mức cao (góc mong muốn, tốc độ lên xuống, chế độ bay)
                ▼
            ESP32 (flight controller: IMU, Kalman, PID, mixer)
                │
                ▼
            4 ESC + motor
```

Nguyên tắc an toàn: ESP32 luôn giữ quyền điều khiển cuối cùng. Nếu mất kết nối với
UNO Q, ESP32 vẫn tự giữ thăng bằng và chuyển sang chế độ an toàn, giống cơ chế
failsafe khi mất sóng tay điều khiển.

## Các hướng có thể làm ở Project 2

Các hướng dưới đây là ý tưởng ban đầu, chưa chốt:

- Nhận diện và bám theo vật thể bằng camera.
- Nhận diện vùng hạ cánh hoặc marker để hạ cánh chính xác.
- Ghi và phân tích dữ liệu bay (log IMU, PID) trên Linux để hỗ trợ chỉnh hệ số.
- Giao tiếp không dây (Wi-Fi) để giám sát drone từ máy tính.

Việc đầu tiên cần làm là thiết kế giao thức truyền lệnh qua UART giữa UNO Q và ESP32,
gồm: định dạng gói tin, tần số gửi, kiểm tra lỗi (CRC) và cơ chế timeout.
