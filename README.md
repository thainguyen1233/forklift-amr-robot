# Xe nâng tự hành AMR – ROS 2 Humble

Robot xe nâng tự hành (AMR) cỡ nhỏ: lập bản đồ bằng LiDAR, tự định vị, điều hướng
bằng Nav2, tự tiếp cận pallet, chèn càng, nâng, chở tới điểm giao rồi hạ hàng.
Phần mềm chạy trên **ROS 2 Humble**; xe thật dùng **Raspberry Pi + ESP32**, mô phỏng
dùng **Gazebo Fortress**.

> **Dành cho nhóm phát triển tiếp theo.** Repo này là bản khung của một đồ án đã hoàn thành.
> Một số module đã được gỡ và một số thông số đã đưa về giá trị khởi điểm, để nhóm sau
> tự thiết kế, hiệu chuẩn và cải tiến. Xem [Bài toán cho khóa sau](#bài-toán-cho-khóa-sau)
> trước khi bắt đầu. GIF và kết quả bên dưới là của hệ thống hoàn chỉnh.

<!-- Thêm ảnh hoặc GIF xe thật tại đây, ví dụ: ![Xe nâng AMR](docs/images/robot.jpg) -->

<p align="center">
  <img src="docs/images/mission_sim.gif" width="600" alt="Mô phỏng nhiệm vụ lấy – giao pallet">
</p>

<p align="center"><i>Một chu trình lấy – giao pallet trong mô phỏng (dựng từ dữ liệu
<code>results/final/dynamic_mission/nominal/mission.csv</code>)</i></p>

![Quỹ đạo nhiệm vụ lấy–giao pallet trong mô phỏng](results/final/dynamic_mission/trajectories.png)

## Tính năng của hệ thống hoàn chỉnh

- **Lập bản đồ (SLAM)** bằng SLAM Toolbox; xuất thêm bản đồ xác suất và quỹ đạo xe.
- **Định vị AMCL** kết hợp **EKF** (odometry bánh + gyro IMU MPU6500).
- **Điều hướng Nav2** với bộ bám đường **MPPI** (tùy chọn RPP), chạy được cả tiến và lùi.
- **Nhiệm vụ lấy–giao pallet**: chọn ô lấy/ô đặt trên RViz, xe tự chạy nhiều chuyến:
  tới pallet → căn chỉnh bằng LiDAR → chèn càng → nâng → chở → hạ → lùi ra.
- **Tránh vật cản động** và lớp an toàn `command_gate`: giới hạn tốc độ, dừng khi
  LiDAR thấy vật cản gần, khóa di chuyển khi càng đang nâng/hạ.
- **Điều khiển tay** bằng bàn phím hoặc tay cầm PS4.
- **Hai kiểu bánh** chọn khi launch: cao su skid-steer (mặc định) hoặc mecanum.

## Phần cứng

| Thành phần | Linh kiện |
|---|---|
| Máy tính trên xe | Raspberry Pi (Ubuntu 22.04, ROS 2 Humble) |
| Vi điều khiển | ESP32 DevKit WROOM 38 chân, giao tiếp USB/UART 115200 baud |
| Động cơ bánh | 4 × GA25-370 60 rpm có encoder A/B, driver BTS7960 |
| Bánh xe | Cao su V3 Ø85 mm (skid-steer) hoặc mecanum Ø100 mm |
| Cơ cấu nâng | Vít me + NEMA17, driver TB6600, công tắc hành trình dưới |
| Cảm biến | LiDAR YDLIDAR, IMU MPU6500 (I2C trên Pi) |
| Máy trạm | Laptop chạy Nav2, RViz, nhiệm vụ; nối với Pi qua Wi-Fi |

Thông số đo đạc của xe nằm trong [config/robot_measurements.yaml](config/robot_measurements.yaml).

## Kiến trúc hệ thống

```
   Raspberry Pi (trên xe)                         Laptop
 ┌──────────────────────────┐   Wi-Fi /    ┌──────────────────────────────┐
 │ LiDAR driver ─► /scan_raw│ CycloneDDS   │ AMCL + EKF ─► Nav2 (MPPI)    │
 │ MPU6500 ─► /imu          │◄────────────►│ Task manager (lấy–giao)      │
 │ esp32_bridge ◄─ command  │              │ RViz + panel nhiệm vụ        │
 │        gate              │              └──────────────────────────────┘
 └────────────┬─────────────┘
              │ USB/UART (CSV)
       ┌──────▼──────┐
       │   ESP32     │  PID tốc độ 4 bánh (100 Hz), đọc encoder,
       │  firmware   │  điều khiển bước nâng, công tắc hành trình
       └─────────────┘
```

Luồng lệnh vận tốc: `Nav2 / docking → motion_mux → velocity smoother →
navigation_guard → command_gate → esp32_bridge → ESP32`. Mọi lệnh đều đi qua
`command_gate`, không node nào phát thẳng vào bánh.

## Cấu trúc thư mục

| Đường dẫn | Nội dung |
|---|---|
| `src/forklift_bringup/` | Các file launch (mô phỏng, xe thật, mapping, navigation, nhiệm vụ) |
| `src/forklift_description/` | URDF từ CAD, mesh, hình học xe |
| `src/forklift_control/` | Command gate, an toàn LiDAR, teleop bàn phím/PS4 |
| `src/forklift_navigation/` | SLAM, AMCL, Nav2/MPPI, bản đồ, theo dõi vật cản |
| `src/forklift_task_manager/` | Lập tuyến, docking bằng LiDAR, nhiệm vụ lấy–giao |
| `src/forklift_lift/` | Giám sát nâng: homing, khóa liên động, xử lý lỗi |
| `src/forklift_interfaces/` | Message và action riêng của dự án |
| `src/forklift_hardware/` | Cầu nối ESP32, driver MPU6500, MCU giả để thử |
| `src/forklift_rviz/` | Plugin RViz chọn ô pallet và chạy nhiệm vụ |
| `firmware/esp32/` | Firmware ESP32 (Arduino) |
| `docs/` | Tài liệu thiết kế và hướng dẫn chi tiết |
| `results/final/` | Kết quả kiểm thử nhiệm vụ trong mô phỏng |

Các gói `mecanum_*` là mã gốc được giữ lại để đối chiếu, có `COLCON_IGNORE` nên không build.

## Cài đặt

Yêu cầu: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress (chỉ cần cho mô phỏng).

```bash
mkdir -p ~/ros_ws && cd ~/ros_ws
git clone https://github.com/thainguyen1233/forklift-amr-robot.git forklift
cd forklift
source /opt/ros/humble/setup.bash

sudo apt install python3-colcon-common-extensions python3-rosdep ros-humble-rmw-cyclonedds-cpp
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
```

Mỗi terminal mới cần `source /opt/ros/humble/setup.bash && source install/setup.bash`.

## Chạy mô phỏng

> Cần hoàn thành bài toán **B6 (world Gazebo)**, **B2 (scan relay)** và **B3 (docking)**
> trước khi các lệnh dưới chạy được.

**Nhiệm vụ lấy–giao pallet** (file `p6.launch.py` là một phần của bài toán B7):

```bash
ros2 launch forklift_bringup p6.launch.py
```

Trong RViz, dùng **Pick slot** (phím A) đặt các ô lấy hàng, **Drop slot** (phím B)
đặt các ô giao hàng, rồi bấm **Run mission** trong panel *Pallet mission*.
Xe chạy lần lượt từng cặp ô, mỗi chuyến một pallet.

**Lái tay và nâng càng:**

```bash
ros2 launch forklift_bringup sim.launch.py auto_home:=true
ros2 run forklift_control arrow_teleop.py       # terminal khác
```

| Phím | Chức năng |
|---|---|
| ↑ / ↓ | Tiến / lùi |
| ← / → | Quay trái / phải |
| R / F | Nâng / hạ càng 1 cm |
| H | Homing càng |
| Space | Dừng |

**Lập bản đồ / điều hướng riêng:**

```bash
ros2 launch forklift_bringup mapping.launch.py
ros2 launch forklift_bringup navigation.launch.py
```

## Chạy xe thật

> Cần hoàn thành **B1 (cầu nối ESP32)**, **B2**, **B5 (firmware chính)** và hiệu chuẩn
> ở mục **C** trước khi chạy xe thật.

Hai máy dùng chung `ROS_DOMAIN_ID` và **bắt buộc dùng CycloneDDS**. Fast DDS mặc định
làm `/tf` qua Wi-Fi trễ 1–3 s, khiến định vị và nhiệm vụ bị lỗi.

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/ros_ws/forklift/config/cyclonedds_unicast.xml
```

**Trên Pi** (ESP32 và LiDAR cắm USB vào Pi):

```bash
ros2 launch forklift_bringup lidar.launch.py    # terminal 1
ros2 launch forklift_bringup real.launch.py     # terminal 2: ESP32 + IMU + command gate
```

**Trên laptop:**

```bash
# Lập bản đồ, lái bằng arrow_teleop.py, lưu bằng nút Save Map trong RViz
ros2 launch forklift_bringup mapping_real.launch.py

# Định vị + điều hướng + nhiệm vụ trên bản đồ đã lưu
ros2 launch forklift_bringup navigation_real.launch.py map:=$HOME/maps/forklift_real.yaml
```

Nạp firmware (sau khi làm B5): mở `firmware/esp32/forklift_esp32/` bằng Arduino IDE, chọn board
*ESP32 Dev Module* và upload. Tham số chân, PID và encoder nằm trong
[board_config.h](firmware/esp32/forklift_esp32/board_config.h).

## Kết quả

- Mô phỏng: chu trình lấy–giao pallet hoàn chỉnh, gồm các kịch bản hủy giữa chừng,
  mất scan, thiếu pallet và pallet bị xoay. Xem
  [báo cáo kiểm thử](results/final/dynamic_mission/README.md).
- Xe thật: đã lập bản đồ, định vị và điều hướng; chu trình lấy–giao tự động
  trên xe thật chưa nghiệm thu, là hướng để nhóm sau hoàn thiện.

## Bài toán cho khóa sau

Mỗi bài toán ghi **yêu cầu** và **giao diện** cần khớp với phần còn lại của hệ thống.
Cách thiết kế và thuật toán do nhóm tự chọn; được phép thay đổi giao diện nếu sửa
đồng bộ các node liên quan và ghi lại lý do.

### B. Module cần xây dựng

| # | Module | Yêu cầu | Giao diện cần có |
|---|---|---|---|
| B1 | `forklift_hardware/scripts/esp32_bridge.py` | Node ROS 2 trên Pi nói chuyện với ESP32 qua USB/UART: gửi lệnh vận tốc bánh và lệnh nâng, đọc encoder, tính odometry, phát trạng thái, xử lý mất kết nối và lỗi an toàn. Thêm lại node vào `real.launch.py` và `CMakeLists.txt`. | Nhận `/cmd_vel` (Twist), `/safety/estop` (Bool). Phát `/odom`, `/joint_states`, `/lift/state` (`forklift_interfaces/LiftState`), `/lift/moving`, `/esp32/status`, `/diagnostics`. Service `/esp32/arm` (SetBool), `/esp32/reset`, `/lift/stop`, `/lift/reset` (Trigger). Giao thức: [docs/uart_protocol.md](docs/uart_protocol.md), tham số: `config/esp32.yaml`, `config/wheels_real.yaml`. |
| B2 | `forklift_navigation/scripts/scan_relay.py` | Chuyển scan thô của LiDAR sang scan dùng cho định vị/điều hướng. Khi xe đang chở hàng, loại các điểm do chính pallet che LiDAR mà **không** xóa vật cản thật. | Nhận `/scan_raw`, `/mission/loaded` (Bool). Phát `/scan`. Service `~/drop_scan` (SetBool) để giả lập mất scan khi kiểm thử. Hình học xe/tải: `forklift_description/config/robot.yaml`. |
| B3 | `forklift_task_manager/forklift_task_manager/docking.py` | Thư viện nhận dạng mặt pallet từ một khung LiDAR và quyết định khi nào đủ thẳng hàng để chèn càng. | Hàm `detect_face(scan, expected, width, expected_yaw, width_range, stats)` trả pose mặt pallet hoặc `None`; `can_advance(distance_error, lateral_error, yaw_error, lateral_tolerance, insert, yaw_tolerance)`; tiện ích `wrap(angle)`, `clamp(v, limit)`. Được `task_manager.py` và `dynamic_mission.py` gọi. |
| B4 | `forklift_navigation/scripts/obstacle_tracking.py` | Thư viện gom cụm điểm LiDAR và theo dõi vật cản qua nhiều khung, phân loại tĩnh / động. | `cluster_points(...)`, lớp `Tracker`, hằng `STATIC`, `DYNAMIC`, `UNKNOWN`. Được `obstacle_tracker.py` và `test_py/test_obstacle_tracking.py` dùng: đọc hai file này để suy ra chữ ký hàm. |
| B5 | `firmware/esp32/forklift_esp32/forklift_esp32.ino`, `firmware_core.h` | Chương trình chính ESP32: vòng điều khiển 100 Hz, đọc lệnh Serial, gọi PID bánh và điều khiển bước nâng, gửi telemetry 20 Hz. | Dùng `board_config.h`, `board_hal.h/.cpp`, `firmware_core.cpp` đã có. Giao thức: [docs/uart_protocol.md](docs/uart_protocol.md). |
| B6 | `src/forklift_gazebo/` | Gói world Gazebo Fortress: kho có pallet, bridge ROS–Gazebo. | Bridge phát `/clock`, `/scan_raw`, `/imu/sim`. `forklift_bringup/launch/sim.launch.py` đang tìm `worlds/<tên>.sdf` và `config/bridge.yaml` trong gói này. |
| B7 | `forklift_bringup/launch/p5.launch.py`, `p6.launch.py` | Launch kiểm thử nâng (P5) và nhiệm vụ lấy–giao đầy đủ trong mô phỏng (P6). | Tham khảo `sim.launch.py`, `navigation.launch.py`, `mission.launch.py`; script `scripts/run_p5_checks.py`, `run_p6_checks.py` gọi hai launch này. |
| B8 | `forklift_navigation/scripts/auto_localize.py` | Tự ước lượng pose ban đầu của xe trên bản đồ bằng cách so khớp scan với map, rồi gửi cho AMCL. Thêm lại node vào `navigation_real.launch.py`. | Nhận `/map`, `/scan`. Phát `/initialpose` (PoseWithCovarianceStamped). |

### C. Thông số cần hiệu chuẩn trên xe thật

Các giá trị dưới đây đang ở mức **khởi điểm**, xe vẫn chạy nhưng chưa tốt. Mỗi chỗ
có chú thích `[BÀI TẬP]` trong file.

| # | File | Việc cần làm |
|---|---|---|
| C1 | `firmware/esp32/forklift_esp32/board_config.h` | Tune PI vận tốc bánh (`wheel_pi`) và đo feedforward ma sát (`wheel_static_duty`, `wheel_velocity_duty`). |
| C2 | `src/forklift_hardware/config/wheels_real.yaml` | Hiệu chuẩn `wheel_radius` và `kinematic_sum` (nửa vết bánh hiệu dụng của skid-steer). |
| C3 | `src/forklift_hardware/config/ekf_real.yaml` | Chọn nguồn tin cho từng trạng thái (bánh / gyro) và covariance. |
| C4 | `src/forklift_navigation/config/nav2_mppi.yaml` | Tinh chỉnh critic MPPI để bám đường tiến/lùi và dừng chính xác trước pallet. |

### Quy tắc an toàn

- **Không nới** các giới hạn an toàn: `max_wheel_speed`, `vx_max`/`vx_min`/`wz_max`,
  `command_gate.yaml`, `scan_safety`, giới hạn nâng và khóa di chuyển khi nâng.
- Thử bánh lần đầu khi **kê xe lên**, tay đặt ở công tắc nguồn động lực.
- Firmware chưa có watchdog Serial: nếu mất USB, bánh có thể giữ lệnh cuối, phải ngắt nguồn tay.

### Gợi ý hướng đột phá

- Nhận dạng pallet bằng camera / thẻ ArUco thay vì chỉ LiDAR.
- Cảm biến tải thật trên càng (loadcell / công tắc) thay cho phản hồi giả định.
- Watchdog Serial và E-stop phần cứng trên ESP32.
- Điều phối nhiều xe hoặc giao diện web giao nhiệm vụ.

## Tài liệu chi tiết

- [Nhiệm vụ lấy–giao chọn ô trên RViz](docs/dynamic_mission.md)
- [Điều hướng theo đường cong tiến/lùi](docs/curved_navigation.md)
- [Điều khiển ESP32 và giao thức UART](docs/esp32_manual_control.md), [uart_protocol.md](docs/uart_protocol.md)
- [EKF và IMU](docs/ekf_mpu6050.md)
- [LiDAR trên Pi và kết nối laptop](docs/ydlidar_pi.md)
- [Bản đồ xác suất](docs/probability_mapping.md)
- [Mô hình CAD xe nâng](docs/forklift_model.md)

## Nguồn kế thừa và giấy phép

Dự án phát triển từ [Trkkhrmn/ros2_amr_mecanumbot](https://github.com/Trkkhrmn/ros2_amr_mecanumbot)
(giấy phép MIT, © 2025 Tarik Kahraman); các gói `forklift_*`, firmware ESP32 và
nhiệm vụ xe nâng được xây dựng thêm trong đồ án này. Xem [LICENSE](LICENSE) và
thư mục [third_party/](third_party/).

## Tác giả

**thainguyen1233** – [github.com/thainguyen1233](https://github.com/thainguyen1233)
