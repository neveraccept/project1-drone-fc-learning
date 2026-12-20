# Code thử nghiệm trên Arduino UNO Q

Thư mục này dành cho code mình viết lúc thử nghiệm trên Arduino UNO Q, trước khi
chuyển sang tìm hiểu dự án ESP32_FC. Code đó hiện vẫn nằm trên bộ nhớ của board.

## Cách lấy code từ UNO Q ra máy tính

UNO Q có hai phần:
- **MPU Qualcomm QRB2210** chạy Debian Linux.
- **MCU STM32U585** chạy sketch Arduino trên Zephyr.

Các app và sketch tạo bằng Arduino App Lab được lưu ở phía Linux, nên có thể chép
chúng ra máy tính.

1. **Dùng App Lab:** mở app, chọn xuất hoặc sao chép thư mục dự án ra máy tính.
2. **Dùng SSH/SCP** (board và máy tính cùng mạng):
   ```bash
   # tìm thư mục chứa app trên board (thường nằm trong thư mục home của user arduino)
   ssh arduino@<địa-chỉ-IP-của-board> "ls ~"
   # chép cả thư mục về máy
   scp -r arduino@<địa-chỉ-IP-của-board>:~/<thư-mục-app> ./uno-q/
   ```
3. **Dùng adb** (cắm USB-C): `adb pull <đường-dẫn-trên-board> ./uno-q/`

Đường dẫn và tên user ở trên cần kiểm tra lại trên board thật. Mỗi phiên bản App Lab
có thể lưu ở chỗ khác nhau.

Chép xong thì commit vào thư mục này, kèm một dòng mô tả code đó làm gì và đang ở
mức nào (chưa chạy, đã đọc được cảm biến...).
