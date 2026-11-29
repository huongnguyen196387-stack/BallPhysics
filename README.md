# Bóng Vật Lý (Android, C++)

Game mô phỏng bóng: nắm - kéo - ném bằng ngón tay, nghiêng máy để đổi trọng lực.

- Chạm bóng: nắm và ném | Chạm chỗ trống: tạo bóng mới
- Nghiêng điện thoại: đổi hướng trọng lực
- Phím tăng âm lượng: hất bóng lên | Phím giảm âm lượng: reset

## Build bằng GitHub Actions
1. Đẩy toàn bộ thư mục này lên một repo GitHub (nhánh main).
2. Vào tab **Actions** -> workflow **Build APK** (hoặc bấm *Run workflow*).
3. Chạy xong, mở lần chạy đó, tải **BallPhysics-APK** ở mục Artifacts, giải nén ra `app-debug.apk` rồi cài vào máy.
