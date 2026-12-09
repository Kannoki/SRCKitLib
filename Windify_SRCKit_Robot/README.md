# Robot hai bánh và góc đích

Robot dùng encoder quadrature của hai bánh để ước lượng X/Y và góc hướng. Mốc sau mỗi lần `begin()` thành công là `(0 cm, 0 cm, 0°)`. Trục X hướng tiến ban đầu, Y hướng sang trái, góc tăng khi quay trái và được chuẩn hóa về `[0, 360)`.

Khởi tạo mặc định dùng DRV8871 theo pinout RC_Car: motor trái IN1/IN2 là GPIO4/17, phải là GPIO19/21. Encoder trái là GPIO18/5, phải GPIO23/22. Chế độ driver hai đầu vào phát PWM trên một đầu vào theo chiều chạy, giữ đầu kia ở 0; dừng thả cả hai về 0, phanh đưa cả hai lên 1 theo [bảng điều khiển DRV8871 của TI](https://www.ti.com/lit/ds/symlink/drv8871.pdf).

Nhập đường kính bánh và khoảng cách giữa tâm hai bánh bằng **mm** qua `setDimensions()`. Số xung quadrature mỗi vòng bánh lấy từ cấu hình Encoder, gồm hệ số hộp số. Giá trị encoder phải tăng khi bánh chạy tiến. Dùng `invertEncoder` trong cấu hình motor nếu cần đảo dấu. Không reset bộ đếm encoder trong lúc đang theo dõi vị trí; khởi tạo lại Robot để đặt mốc mới.

```cpp
WindifySrcKitRobot robot;
robot.begin(1, 2);
robot.setDimensions(80, 160);
robot.setSpeed(45, 30);
robot.setSpeedRatio(50, 100);
robot.moveCentimeters(30, true);
robot.turnToDegrees(90);  // Quay đến hướng 90° tính từ mốc, dùng đường ngắn nhất.
const auto position = robot.pose();
Serial.println(position.xCm);
Serial.println(position.yCm);
Serial.println(position.headingDegrees);
```

`setSpeedRatio(left, right)` nhận phần trăm từ -100 đến 100 của tốc độ cơ sở. Số âm chạy lùi, 0 giữ bánh đứng yên. Tỉ lệ được áp dụng khi bắt đầu lệnh di chuyển tiếp theo; không tự khởi động motor. Với lệnh cm, quãng đường là chiều dài cung đi được của **tâm robot**. Khi hai tỉ lệ có tổng bằng 0, dùng lệnh quay góc hoặc quay theo giây vì tâm robot không tiến được quãng đường dương.

`turnDegrees()` quay thêm một góc có dấu, `turnToDegrees()` quay đến hướng đích tương đối với mốc khởi tạo. Ví dụ robot đang ở 90°, gọi `turnToDegrees(90)` sẽ giữ nguyên hướng. Góc đích 270° tương đương -90°. Các lệnh quay theo encoder dùng tốc độ cơ sở, độc lập với tỉ lệ chạy cong; mặc định phanh sau khi quay.

`moveForSeconds()` và `turnForSeconds()` đo vị trí bằng encoder trong lúc chạy, dù điều kiện dừng là thời gian. Đường kính bánh và khoảng cách bánh vẫn được dùng để tính tọa độ. Gọi `update()` trong vòng lặp C++ để theo dõi chuyển động giữa các lệnh; bộ sinh mã block tự thêm lời gọi này. `pose()` cũng lấy mẫu mới trước khi trả về kết quả.

Với hai quãng đường bánh `dL`, `dR` và khoảng cách bánh `B`, thuật toán dùng `dθ = (dR - dL) / B` và `ds = (dL + dR) / 2`, rồi tích phân cung tròn bằng góc giữa bước. Quãng quay tại chỗ của mỗi bánh là `|θ| × B / 2`. Mỗi bánh dừng riêng khi encoder đạt mục tiêu; mất tiến triển trong 750 ms sẽ dừng chuyển động. Không cần cấp phát bộ nhớ động cho tọa độ.

Đây là vị trí ước lượng bằng encoder. Trượt bánh và sai số kích thước/cấu hình sẽ tích lũy sai số; cần đo và hiệu chỉnh trên xe thực tế. Tham khảo [mô hình differential drive và phản hồi encoder của ROS](https://control.ros.org/rolling/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html).
