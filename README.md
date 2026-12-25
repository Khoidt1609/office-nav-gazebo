# Hệ thống điều hướng thông minh cho xe tự hành trong môi trường văn phòng

Đồ án cuối kì môn **Chuyên đề 2 (IT) – Xe tự hành** (VKU).
Mô phỏng một robot tự hành đi trong văn phòng bằng **Gazebo + ROS 2 Humble + Nav2**: quét bản đồ (SLAM), tự lập đường đi (A\*), tự đi tới đích và né vật cản, kể cả người đi lại.

## Tính năng

- World văn phòng 12 m x 8 m: sảnh, phòng A, phòng B, trụ, bàn, tủ, cửa rộng 1,2 m.
- Robot TurtleBot3 waffle (differential drive, LiDAR 2D).
- Lập bản đồ bằng **Cartographer SLAM**.
- Định vị bằng **AMCL**, điều hướng bằng **Nav2**.
- Lập đường toàn cục bằng **A\*** (có thể đổi sang Dijkstra), điều khiển cục bộ bằng **DWB** (bản phát triển của DWA).
- **Vật cản động**: hai người đi qua lại, cắt ngang đường robot.
- Script tự động gửi robot đi nhiều điểm và ghi kết quả ra file CSV để so sánh.

## Môi trường

| Thành phần | Phiên bản |
|---|---|
| Hệ điều hành | Windows 11 + WSL2 (Ubuntu 22.04), dùng WSLg để hiện giao diện |
| ROS 2 | Humble |
| Mô phỏng | Gazebo Classic 11 (`gazebo_ros_pkgs`) |
| Robot | TurtleBot3 waffle (`TURTLEBOT3_MODEL=waffle`) |
| Điều hướng | Nav2 (`ros-humble-navigation2`, `ros-humble-nav2-bringup`) |
| SLAM | `turtlebot3_cartographer` |

Hướng dẫn cài đặt chi tiết: [`huong-dan-cai-dat-gazebo-ros2.md`](huong-dan-cai-dat-gazebo-ros2.md).

## Cấu trúc thư mục

| File | Việc |
|---|---|
| `office.world` | World văn phòng tĩnh |
| `office_nav.launch.py` | Mở Gazebo với world tĩnh và đặt robot vào |
| `office_dynamic.world` | World văn phòng + 2 người đi lại (hình học tĩnh giống `office.world`) |
| `office_dynamic.launch.py` | Mở world động và bật 2 người đi lại |
| `walker_patrol.py` | Node điều khiển một người đi qua lại |
| `run_goals.py` | Gửi robot đi 4 điểm nhiều lượt, ghi kết quả ra CSV |
| `map/office_map.yaml`, `map/office_map.pgm` | Bản đồ đã quét bằng SLAM |
| `nav2_astar.yaml` | Tham số Nav2 có bật A\* |
| `floor_plan.png`, `floor_plan_dynamic.png` | Sơ đồ mặt bằng (và làn đi của 2 người) |
| `HUONG_DAN.md` | Hướng dẫn từng bước: world, SLAM, Nav2 |
| `HUONG_DAN_VAT_CAN_DONG.md` | Hướng dẫn vật cản động và so sánh số liệu |

## Cài đặt nhanh

```bash
git clone https://github.com/<TEN_BAN>/<TEN_REPO>.git ~/office_demo
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup -y
```

Cần cài thêm ROS 2 Humble, Gazebo và TurtleBot3 theo file hướng dẫn cài đặt ở trên.

## Chạy demo

Mỗi terminal đều cần `source /opt/ros/humble/setup.bash` và `export TURTLEBOT3_MODEL=waffle`.

### 1. Quét bản đồ (chỉ làm một lần, repo đã có sẵn bản đồ)

```bash
# Terminal 1
ros2 launch ~/office_demo/office_nav.launch.py
# Terminal 2
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
# Terminal 3
ros2 run turtlebot3_teleop teleop_keyboard
```

Lái robot đi hết văn phòng (cả hai phòng), rồi lưu bản đồ:

```bash
mkdir -p ~/office_demo/map
ros2 run nav2_map_server map_saver_cli -f ~/office_demo/map/office_map
```

Tắt hết trước khi chạy Nav2 (không chạy SLAM và Nav2 cùng lúc).

### 2. Điều hướng trong world tĩnh

```bash
# Terminal 1
killall -9 gzserver gzclient 2>/dev/null
ros2 launch ~/office_demo/office_nav.launch.py
# Terminal 2
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True \
  map:=$HOME/office_demo/map/office_map.yaml \
  params_file:=$HOME/office_demo/nav2_astar.yaml
```

Trong RViz: bấm **2D Pose Estimate** và kéo tại vị trí robot (xuất phát ở khoảng x = -5,0; y = -0,3), rồi bấm **Nav2 Goal** để chọn đích. Chưa đặt Pose Estimate thì robot sẽ không đi.

### 3. Điều hướng với vật cản động

```bash
# Terminal 1: world có 2 người đi lại
killall -9 gzserver gzclient 2>/dev/null
ros2 launch ~/office_demo/office_dynamic.launch.py
# Terminal 2: Nav2 (giống bước 2)
# Terminal 3: tự động gửi robot đi 4 điểm, 3 lượt
cd ~/office_demo
python3 run_goals.py --laps 3 --tag dynamic
```

Kết quả lưu vào `results_dynamic.csv` (kết quả từng đích, thời gian mô phỏng, quãng đường, số lần Nav2 phải phục hồi). Chạy lại với world tĩnh và `--tag static` để so sánh.

## Thuật toán

| Vai trò | Thuật toán |
|---|---|
| Lập bản đồ | Cartographer (graph-based SLAM) |
| Định vị | AMCL (Adaptive Monte Carlo Localization, bộ lọc hạt) |
| Lập đường toàn cục | A\* (bật bằng `use_astar: true`; đặt `false` để dùng Dijkstra) |
| Điều khiển cục bộ | DWB, bản phát triển của DWA (Dynamic Window Approach) |
| Né vật cản | Costmap cục bộ cập nhật từ LiDAR, Nav2 lập lại đường theo chu kỳ khoảng 1 lần/giây |

## Phần cứng dự kiến cho xe thật

Raspberry Pi 4, ESP32, RPLIDAR A1, 4 cảm biến siêu âm HC-SR04, IMU MPU6050, mạch điều khiển động cơ TB6612FNG, pin LiPo 3S, cảm biến dòng INA219, mạch hạ áp, bánh caster và cơ cấu vi sai (differential drive). Công suất tiêu thụ ước tính khoảng 15 đến 17 W. Phần cứng chỉ dùng cho báo cáo; bản demo chạy hoàn toàn trong mô phỏng.

## Lỗi thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `Service /spawn_entity unavailable` | `source /usr/share/gazebo/setup.sh`, cài đủ gói `gazebo_ros_pkgs`, `killall -9 gzserver gzclient` rồi chạy lại |
| Nav2 báo `Navigation: inactive`, log có `FATAL ... does not exist` | Dùng file tham số của đúng phiên bản Nav2 đã cài (xem mục dưới) |
| Robot không đi khi đặt goal | Chưa đặt 2D Pose Estimate; hoặc kiểm tra `ros2 lifecycle get /bt_navigator` phải là `active` |
| Cửa sổ Gazebo trắng, tiêu đề có `[WARN:COPY MODE]` | Đó là cảnh báo WSLg vẽ bằng phần mềm. `wsl --shutdown` rồi chạy lại, hoặc `export LIBGL_ALWAYS_SOFTWARE=1` |
| Hai người không di chuyển | `ros2 topic echo /walker_1/cmd_vel` có dữ liệu không; xem log của plugin `libgazebo_ros_planar_move.so` |
| Sửa world trong Gazebo rồi lưu mà mở lại mất | Launch file luôn nạp world mặc định; sửa trực tiếp file `.world` hoặc tham số `world:=` |

### Tạo `nav2_astar.yaml` từ tham số của Nav2 đã cài

Tên plugin trong file tham số (`nav2_navfn_planner::NavfnPlanner` hay `nav2_navfn_planner/NavfnPlanner`) phụ thuộc phiên bản Nav2. Dùng file đi kèm bản đã cài để tránh lỗi:

```bash
cp /opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml ~/office_demo/nav2_astar.yaml
sed -i -E 's/use_astar:\s*[Ff]alse/use_astar: true/' ~/office_demo/nav2_astar.yaml
grep -n "use_astar" ~/office_demo/nav2_astar.yaml
```

## Giới hạn

- Hai người trong mô phỏng đi theo làn cố định và không tránh robot; người thật khó đoán hơn.
- LiDAR 2D chỉ thấy vật cản ở một mặt phẳng ngang.
- Phần vật cản động được kiểm tra bằng logic và hình học; cần chạy thực tế trên Gazebo để đánh giá hành vi của Nav2.


