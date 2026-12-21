# Thuật ngữ và từ viết tắt

Xếp theo bảng chữ cái. Cột "Xem" chỉ note giải thích kĩ nhất.

## Từ viết tắt

| Viết tắt | Tiếng Anh | Nghĩa | Xem |
|---|---|---|---|
| ALT HOLD | Altitude Hold | chế độ giữ độ cao: cần ga đặt tốc độ lên xuống | 01, 05 |
| BEC | Battery Eliminator Circuit | mạch hạ áp từ pin xuống 5 V cấp cho mạch điều khiển | firmware/PHAN-CUNG.md |
| CRC | Cyclic Redundancy Check | mã kiểm tra lỗi gắn kèm gói tin | 06 |
| CRSF | Crossfire protocol | giao thức số giữa bộ thu và FC (dùng trên ExpressLRS) | 06 |
| CS | Chip Select | chân chọn thiết bị trên bus SPI | 06 |
| DLPF | Digital Low-Pass Filter | bộ lọc thông thấp số bên trong cảm biến | 02 |
| DRDY | Data Ready | cờ báo cảm biến đã có mẫu mới | 03 |
| DShot | Digital Shot | giao thức số từ FC tới ESC | 06 |
| ELRS | ExpressLRS | hệ thống truyền sóng điều khiển mã nguồn mở | 06 |
| ESC | Electronic Speed Controller | mạch điều tốc, biến lệnh của FC thành dòng điện cho motor không chổi than | 01, 06 |
| FC | Flight Controller | bộ điều khiển bay | 00 |
| FreeRTOS | Free Real-Time Operating System | hệ điều hành thời gian thực chạy trên ESP32 | 01 |
| GPIO | General-Purpose Input/Output | chân vào/ra đa dụng của vi điều khiển | 01 |
| I2C | Inter-Integrated Circuit | bus 2 dây (SDA, SCL), dùng cho BMP388 | 06 |
| IIR | Infinite Impulse Response | bộ lọc đệ quy; trong BMP388 dùng để làm mượt áp suất | 03 |
| IMU | Inertial Measurement Unit | khối đo quán tính: gyro + gia tốc kế | 02 |
| KF | Kalman Filter | bộ lọc Kalman | 04 |
| LEDC | LED Control | bộ tạo PWM phần cứng của ESP32, dùng để xuất xung ESC | 01 |
| LSB | Least Significant Bit | một đơn vị nhỏ nhất của số thô từ cảm biến | 02 |
| MCU | Microcontroller Unit | vi điều khiển | |
| MEMS | Micro-Electro-Mechanical Systems | cảm biến cơ điện tử kích thước micro | 02 |
| MPU | Microprocessor Unit | vi xử lý (chạy được hệ điều hành như Linux) | uno-q |
| ODR | Output Data Rate | tốc độ cảm biến cho ra mẫu mới | 03 |
| OSR | Oversampling Rate | số lần đo lặp để lấy trung bình cho một mẫu | 03 |
| PID | Proportional–Integral–Derivative | bộ điều khiển tỉ lệ – tích phân – vi phân | 05 |
| PWM | Pulse-Width Modulation | điều chế độ rộng xung | 01, 06 |
| RC | Radio Control | tay điều khiển và bộ thu sóng | 06 |
| RMSE | Root Mean Square Error | sai số căn quân phương | simulation |
| SBUS | Serial Bus | giao thức nối tiếp của Futaba giữa bộ thu và FC | 06 |
| SPI | Serial Peripheral Interface | bus 4 dây tốc độ cao, dùng cho ICM-20602 | 06 |
| UART | Universal Asynchronous Receiver-Transmitter | cổng nối tiếp, dùng cho SBUS | 06 |

## Thuật ngữ

| Thuật ngữ | Nghĩa | Xem |
|---|---|---|
| Anti-windup | chống bão hoà tích phân: kẹp khâu I để nó không tăng mãi | 05 |
| Arm / disarm | cho phép / không cho phép motor quay | 01 |
| Bias | sai lệch cố định của cảm biến, ví dụ gyro đứng yên vẫn đọc 0.5 °/s | 02 |
| Complementary filter | bộ lọc bù: trộn gyro (tin ở tần số cao) với gia tốc kế (tin ở tần số thấp) | 04 |
| Độ lợi Kalman (K) | tỉ lệ tin phép đo so với dự đoán, từ 0 đến 1 | 04 |
| Failsafe | chế độ an toàn khi mất sóng: tự hạ cánh rồi tắt máy | 01 |
| Gia tốc kế | cảm biến đo lực riêng (trọng lực + gia tốc chuyển động) | 02 |
| Gyro | con quay hồi chuyển, đo tốc độ góc | 02 |
| Hover throttle | mức ga vừa đủ để drone lơ lửng | 05 |
| Innovation | phần lệch giữa số đo và dự đoán trong Kalman | 04 |
| Lực riêng (specific force) | đại lượng gia tốc kế thực sự đo, $`f = a - g`$; khi đứng yên gia tốc kế đọc 1 g hướng lên | 02 |
| Mixer | khối đổi lệnh ga, roll, pitch, yaw thành 4 lệnh motor | 01 |
| Mômen phản lực | lực xoắn ngược lại mà cánh quạt tác dụng lên thân drone khi quay | 00 |
| Mutex | khoá bảo vệ dữ liệu dùng chung giữa các task | 01 |
| PID xếp tầng (cascade) | hai PID nối tiếp: PID góc sinh tốc độ góc mong muốn cho PID tốc độ góc | 05 |
| Pitch | xoay quanh trục ngang: chúi mũi hoặc ngóc mũi | 00 |
| Roll | xoay quanh trục dọc thân: nghiêng trái hoặc phải | 00 |
| Setpoint | giá trị mong muốn | 05 |
| Task | một luồng công việc chạy song song trong FreeRTOS | 01 |
| Thời gian xác lập | thời gian để hệ ổn định quanh giá trị mong muốn | simulation |
| Vọt lố (overshoot) | phần vượt quá giá trị mong muốn khi đáp ứng | simulation |
| Yaw | xoay quanh trục thẳng đứng: quay đầu | 00 |
