# Chuyên đề 2 – Xe tự hành: bản dựng lại với map demo đã chọn

## Nội dung nâng cấp

Toàn bộ 12 file từ source giữa kỳ vẫn được giữ nguyên. Các file mới dùng hậu tố final hoặc tên riêng. Bản này dùng nguyên world tĩnh và bản đồ PGM từ office-demo-map-update(1).zip; giữ nguyên màu, bàn tủ, vật dụng và điểm giao nhận. Tái sử dụng các model người/xe đẩy cũ, chỉ dời tuyến walker_1 thêm 0,7 m khỏi điểm xuất phát và sử dụng vận tốc patrol của bản dựng lại. Không dùng thuật toán dự đoán va chạm, chỉ điều chỉnh vận tốc theo khoảng cách LiDAR.

| Nội dung | Giữa kỳ | Cuối kỳ |
|---|---|---|
| Văn phòng | 12 × 8 m, 2 phòng | 22 × 14 m, 6 phòng |
| Diện tích | 96 m² | 308 m² (gấp 3,21 lần) |
| Lối đi | Cửa 1,2 m | Cửa 2,8 m, hành lang thông thủy 4,24 m |
| Vật cản động | 2 người | 4 người + 1 xe đẩy |
| Điều hướng | AMCL, A*, DWB | Giữ nguyên thuật toán |
| Vận tốc tiến tối đa | 0,26 m/s | 0,26 m/s; tự hạ theo LiDAR |
| Vật cản động | Chạy riêng mỗi người | Một node điều khiển cả 5 tự động |
| Bản đồ | SLAM từ world cũ | Map đơn giản tạo trực tiếp từ hình học world mới, không chứa vật cản động |

Xe bắt đầu tại (-9,5; 0), hướng +x. Các làn vật cản dài khoảng 2,8–3,4 m, vận tốc 0,18–0,22 m/s. Làn đầu tiên không đi qua nơi xuất phát; các làn không giao nhau. Những người/xe đẩy vẫn độc lập, không có chức năng nhường đường robot.

## Chạy trên WSL Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11

Giải nén ZIP vào thư mục riêng `~/office_final_pretty`, không ghi đè source cũ.
Các file nằm ngay trong thư mục giải nén.

Trước mỗi lần thử mới, **tắt Nav2/RViz trước, Gazebo sau**, bằng Ctrl+C trong terminal đang chạy. Chờ prompt quay lại. Kiểm tra không có phiên Gazebo cũ khi chuẩn bị chạy bản mới. Nếu đang chạy một phiên khác, không dùng lệnh kill cho phiên đó.

```bash
pgrep -a -x gzserver
pgrep -a -x gzclient
```

Nếu phiên mô phỏng office cũ vẫn tồn tại và không còn cần đến, có thể đóng:

```bash
pkill -TERM -x gzclient
pkill -TERM -x gzserver
```

Nếu WSLg bị màn hình đen dai dẳng, đóng các ứng dụng WSL, lưu công việc rồi chạy `wsl --shutdown` **trong PowerShell Windows**; sau đó mở Ubuntu lại. Lệnh này dừng mọi phiên WSL, không phải khởi động lại Windows. Không reset riêng Gazebo trong lúc Nav2 đang chạy, vì thời gian mô phỏng có thể quay về 0 còn các node khác giữ TF cũ.

### Terminal 1 – Gazebo, robot, vật cản và điều chỉnh tốc độ

```bash
cd ~/office_final_pretty
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch "$PWD/office_final.launch.py" dynamic:=true adaptive:=true
```

Đợi Gazebo mở đầy đủ và spawn waffle thành công; manager báo READY cho từng vật cản.
`WAIT_ODOM` ban đầu là bình thường. Không chạy thêm các bản patrol cũ.
Khi chưa gửi goal, robot đứng yên và speed_guard có thể báo WAIT_CMD.

### Terminal 2 – RViz và Nav2

```bash
cd ~/office_final_pretty
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch "$PWD/navigation_final.launch.py"
```

Lệnh dùng lại launch TurtleBot3 giữa kỳ với đúng map và params cuối kỳ. Cũng có thể gọi trực tiếp:

```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True \
  map:=$HOME/office_final_pretty/map/office_final.yaml \
  params_file:=$HOME/office_final_pretty/nav2_final.yaml
```

Đợi Localization và Navigation active. AMCL được cấu hình pose ban đầu trùng vị trí spawn. Nếu scan chưa khớp map hoặc robot không hiện đúng chỗ, dùng **2D Pose Estimate** một lần tại (-9,5; 0) hướng +x. Không chấm lại pose trước mỗi goal.

Bấm **Nav2 Goal**, kéo mũi tên tại một vị trí trống trong phòng theo hướng muốn xe đến. Khi goal hoàn thành, chọn goal mới. Không đặt đích lên vùng bàn/tủ, trong tường hoặc trên vật cản đang đứng.

Gợi ý thử lần lượt: hành lang (-3,0; 0), phòng in (-1; 4,65), phòng lưu trữ (-1; -4,65), phòng họp (8,3; 4,5). Trong hình floor_plan_final.png, điểm xanh là vị trí giao nhận. Có thể xem ảnh để xác định phòng trước khi chọn trên RViz.

### Terminal 3 – kiểm tra vận tốc (không cần để vận hành)

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /speed_guard/state
```

Ctrl+C để dừng lệnh echo rồi kiểm tra các topic sau khi xe đang chạy:

```bash
ros2 topic echo /speed_guard/nearest_distance --once
ros2 topic echo /cmd_vel --once
ros2 topic echo /cmd_vel_guarded --once
ros2 topic info /cmd_vel_guarded -v
ros2 topic info /clock -v
```

`/cmd_vel`: lệnh Nav2 (hoặc teleop) trước giới hạn.
`/cmd_vel_guarded`: lệnh thật sự đưa tới plugin diff_drive của waffle.
Xác nhận topic thứ hai có publisher `speed_guard` và subscriber `turtlebot3_diff_drive`. Nếu không có subscriber, dừng demo và kiểm tra SDF/plugin; không publish trực tiếp để bỏ qua guard.
`/clock` chỉ nên có một publisher mô phỏng. Kiểm tra clock, scan, odom và transform `map -> odom -> base_link` nếu có log thời gian lệch. Dừng cả hai terminal trước khi khởi động lại đồng hồ.

## Điều chỉnh tốc độ

Nhận điểm LiDAR, đưa về frame base_link (TF), tìm khoảng cách theo chiều di chuyển trong dải có nửa bề rộng 0,34 m. Không dùng khoảng cách nhỏ nhất 360° để giảm tốc khi đi cạnh tường. Với lùi, xét phía sau. Với quay tại chỗ, không ép giảm góc xoay chỉ vì tường ở phía trước; dừng quay nếu điểm LiDAR cách tâm dưới 0,27 m.

- CLEAR: khoảng cách ít nhất 1,20 m, giữ lệnh (trần tiến/lùi 0,26 m/s).
- SLOW: khoảng cách 0,42–1,20 m, trần vận tốc tăng tuyến tính theo khoảng cách.
- STOP: vật cản trong dải chuyển động ở 0,42 m trở xuống, dừng tịnh tiến; hoặc quay tại chỗ quá sát.
- TURN_BLOCKED: chỉ hướng quay bị chặn khi quá sát; lệnh tịnh tiến vẫn xét theo chiều chuyển động.
- WAIT_SCAN: thiếu scan/TF mới, gửi zero.
- WAIT_CMD: thiếu lệnh mới, gửi zero.
- BYPASS: tắt giới hạn theo khoảng cách để so sánh.

v_cap = 0,26 × clamp((d − 0,42) / (1,20 − 0,42), 0, 1).
v_out = sign(v_nav) × min(abs(v_nav), v_cap).

Không ép một tốc độ tiến tối thiểu; không tự tạo lệnh lái. Nav2 quyết định hướng né bằng DWB và costmap.
Giữ nguyên tham số vận tốc/góc xoay giữa kỳ, tắt debug trajectory, mở costmap cục bộ 3×3 lên 4×4 m, giảm yêu cầu tiến độ từ 0,5 xuống 0,25 m và cho thêm thời gian nhường đường (10 lên 20 giây).

## So sánh có/không điều chỉnh tốc độ

Khởi động lại cả Gazebo và Nav2 giữa hai lượt để có cùng pose xuất phát và thời gian patrol. Lượt có giới hạn: `dynamic:=true adaptive:=true`. Lượt đối chứng: `dynamic:=true adaptive:=false`. Thử cùng một nhóm goal, ghi thời gian, số lần recovery, goal thành công/thất bại và va chạm quan sát được. Không tự điền kết quả.

Thử world tĩnh: `dynamic:=false adaptive:=true` (map không đổi). Map đã được tạo từ hình học world và không cần quét lại để demo. Nếu thầy yêu cầu SLAM, dùng world tĩnh, Cartographer với use_sim_time:=True, teleop và lưu map khác như hướng dẫn giữa kỳ; không chạy Nav2 và SLAM cùng lúc. Không ghi đè map hình học đang dùng.

## Kiểm tra mã nguồn

```bash
python3 -m unittest discover -s tests -v
```

Các kiểm thử cần NumPy và PyYAML; lệnh tạo lại world/map/hình mặt bằng cần thêm Matplotlib:

```bash
python3 generate_final_world.py
```

Môi trường tạo bản ZIP chưa có ROS/Gazebo nên chỉ xác minh offline (logic, cấu trúc XML/YAML, map, đường đi và các làn). Cần test trên máy bạn để xác nhận remap, định vị, goal nối tiếp và chất lượng né trong mô phỏng. Không cam kết tránh được mọi va chạm với các vật thể đi theo làn cố định; đây là giới hạn thật của bài toán, không phải tính năng dự đoán.

## Các file mới

- final_layout.py: kiến trúc văn phòng, làn, điểm giao nhận.
- generate_final_world.py: đồng bộ world động, map PGM/YAML và sơ đồ từ world tĩnh đã nhập; không thay đổi world tĩnh.
- office_final.world, office_final_dynamic.world: world tĩnh và động.
- office_final.launch.py: Gazebo + Waffle + speed guard + patrol.
- final_robot_model.py: chỉ chỉnh input plugin drive trên bản SDF tạm; không sửa /opt/ros.
- final_patrol_manager.py: năm patrol tự động, tái sử dụng Patrol ở giữa kỳ.
- speed_guard_logic.py, speed_guard.py: logic và node điều chỉnh vận tốc.
- nav2_final.yaml, navigation_final.launch.py: điều hướng từ profile và launch giữa kỳ.
- tests/test_final.py: kiểm thử offline.
- floor_plan_final.png: sơ đồ mặt bằng.
