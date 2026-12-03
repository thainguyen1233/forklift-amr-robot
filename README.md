# Xe nâng tự hành AMR – ROS 2 Humble

Robot xe nâng tự hành (AMR) cỡ nhỏ: lập bản đồ bằng LiDAR, tự định vị, điều hướng
bằng Nav2, tự tiếp cận pallet, chèn càng, nâng, chở tới điểm giao rồi hạ hàng.
Phần mềm chạy trên **ROS 2 Humble**; xe thật dùng **Raspberry Pi + ESP32**, mô phỏng
dùng **Gazebo Fortress**.

<!-- Thêm ảnh hoặc GIF xe thật tại đây, ví dụ: ![Xe nâng AMR](docs/images/robot.jpg) -->

<p align="center">
  <img src="docs/images/mission_sim.gif" width="600" alt="Mô phỏng nhiệm vụ lấy – giao pallet">
</p>

<p align="center"><i>Một chu trình lấy – giao pallet trong mô phỏng (dựng từ dữ liệu
<code>results/final/dynamic_mission/nominal/mission.csv</code>)</i></p>

![Quỹ đạo nhiệm vụ lấy–giao pallet trong mô phỏng](results/final/dynamic_mission/trajectories.png)

## Tính năng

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
 │ LiDAR driver ─► /scan_raw│ ROS 2 DDS    │ AMCL + EKF ─► Nav2 (MPPI)    │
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

sudo apt install python3-colcon-common-extensions python3-rosdep
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
```

Mỗi terminal mới cần `source /opt/ros/humble/setup.bash && source install/setup.bash`.

## Chạy mô phỏng

**Nhiệm vụ lấy–giao pallet**:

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

Pi và laptop cần cùng mạng và cùng `ROS_DOMAIN_ID`.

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

Nạp firmware: mở `firmware/esp32/forklift_esp32/` bằng Arduino IDE, chọn board
*ESP32 Dev Module* và upload. Tham số chân, PID và encoder nằm trong
[board_config.h](firmware/esp32/forklift_esp32/board_config.h).

## Kết quả

- Mô phỏng: chu trình lấy–giao pallet hoàn chỉnh, gồm các kịch bản hủy giữa chừng,
  mất scan, thiếu pallet và pallet bị xoay. Xem
  [báo cáo kiểm thử](results/final/dynamic_mission/README.md).
- Xe thật: đã lập bản đồ, định vị và điều hướng; chu trình lấy–giao tự động
  trên xe thật chưa nghiệm thu.

## Lưu ý an toàn

- **Không nới** các giới hạn an toàn: `max_wheel_speed`, `vx_max`/`vx_min`/`wz_max`,
  `command_gate.yaml`, `scan_safety`, giới hạn nâng và khóa di chuyển khi nâng.
- Thử bánh lần đầu khi **kê xe lên**, tay đặt ở công tắc nguồn động lực.
- Firmware chưa có watchdog Serial: nếu mất USB, bánh có thể giữ lệnh cuối, phải ngắt nguồn tay.

## Hướng phát triển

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
