# Giai đoạn 4 – Hình ảnh, kiện hàng và trải nghiệm demo

Có thể thực hiện **trước hoặc độc lập với dashboard giai đoạn 3**.
Kiện hàng dùng trạng thái nhiệm vụ từ giai đoạn 2 (`/delivery/status`);
không yêu cầu giao diện web. Nếu dashboard đã cài, sử dụng được cả hai.

## 1. Các file mới

```text
office-nav-gazebo/
├── office_showcase.launch.py
├── showcase_scene.py
├── cargo_visual.py
├── HUONG_DAN_SHOWCASE.md
└── tests/
    └── test_showcase.py
```

Không sửa bất kỳ file cũ nào. Launch mới tạo bản sao world và Waffle SDF trong
thư mục tạm và tự dọn dẹp khi shutdown. File `office_final.launch.py` cũ
vẫn chạy như thường. World tĩnh, world động, map PGM/YAML, Nav2, speed_guard
và patrol gốc đều giữ nguyên.

## 2. Trạm giao nhận trong Gazebo

Trạm được đổi màu và đặt ký hiệu trắng trên sàn, giữ tâm tọa độ cũ:

| Màu | Ký hiệu | Vị trí |
|---|---|---|
| Xanh lá | P1 | Phòng in – lấy hàng |
| Xanh lá | P2 | Phòng lưu trữ – lấy hàng |
| Xanh dương | D1 | Phòng hành chính – giao |
| Xanh dương | D2 | Phòng họp – giao |
| Xanh dương | D3 | Phòng nhân viên – giao |
| Nâu vàng | R | Lễ tân – quay về |
| Xanh xám đậm | H | Vị trí xuất phát |

Các ký hiệu, viền và khay robot là **visual SDF**, không có collision.
Không thay đổi hình học vật cản hay file map phục vụ điều hướng.

## 3. Cách kiện hàng hoạt động

Một kiện hàng màu cam có băng dính và nhãn trắng. Khay trên robot là
visual gắn trực tiếp vào base_link. Kiện hàng là model kinematic,
không có collision, không chịu trọng lực và được đặt lại pose bằng
Gazebo Classic state service.

| Trạng thái nhiệm vụ | Vị trí kiện hàng |
|---|---|
| Chưa có nhiệm vụ | Ẩn dưới sàn |
| WAITING_NAV2 / GOING_TO_PICKUP / LOADING | Trước trạm lấy hàng |
| LOADED / GOING_TO_DROPOFF / UNLOADING | Trên khay robot |
| DELIVERED / RETURNING / COMPLETED | Trước trạm giao |
| FAILED / CANCELED | Giữ theo trạng thái hàng hiện tại |

Node `cargo_visual.py` nhận JSON từ `/delivery/status`. Model tên
`office_demo_parcel` được điều khiển qua
`/office_showcase/set_entity_state` (gazebo_msgs/srv/SetEntityState).
Khi mang hàng, nó dùng frame Gazebo `waffle::base_link`; khi ở trạm,
dùng world. Node chỉ di chuyển model minh họa này, **không thay đổi pose
robot, không phát cmd_vel và không có thao tác gắp hàng vật lý**.
Mỗi lần chỉ một yêu cầu service đang chờ, tối đa khoảng 12.5 Hz khi theo
robot. Có thể thấy độ trễ nhẹ nếu Gazebo chạy chậm.

Đây là mô phỏng hình ảnh giao nhận hàng, không phải mô phỏng tải trọng
thực, cơ cấu gắp, quán tính hay va chạm của kiện hàng. Một kiện hàng cho
mỗi nhiệm vụ; nhiệm vụ mới đặt kiện hàng mới về trạm lấy. Khi quay lại
nhiệm vụ mới không lưu kho hàng đã giao. Nếu hủy khi đang mang hàng,
kiện hàng vẫn ở trên robot theo trạng thái báo cáo của giai đoạn 2.

## 4. Chạy demo chỉ với một launch

Tắt phiên Nav2/Gazebo cũ trước khi chạy. Mở terminal tại gốc repo:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch "$PWD/office_showcase.launch.py" dynamic:=true adaptive:=true
```

Launch khởi động Gazebo, robot, speed_guard, vật cản động, cargo_visual
và Nav2/RViz. Nav2 và cargo_visual chỉ được khởi động khi spawn_entity.py
kết thúc với mã thành công. Đợi AMCL và Nav2 active, xác định robot trên
RViz, rồi mới gửi nhiệm vụ.

### Cách chạy không cần dashboard

Terminal 2, tại thư mục repo:
```bash
source /opt/ros/humble/setup.bash
python3 delivery_manager.py --pickup printing --dropoff admin
```

Robot chạy tại P1 → D1 → H. Có thể thử P2 → D2 → R:
```bash
python3 delivery_manager.py --pickup archive --dropoff meeting --return-to reception
```

### Cách chạy với dashboard (nếu đã thêm giai đoạn 3)

Thay lệnh delivery_manager.py bằng:
```bash
source /opt/ros/humble/setup.bash
python3 dashboard_server.py
```
Mở http://localhost:8765, tạo nhiệm vụ. Không gửi nhiệm vụ từ dashboard,
CLI và RViz đồng thời.

Sau khi nhiệm vụ kết thúc, có thể tạo nhiệm vụ mới mà không restart
Gazebo/Nav2. Nếu cần khởi động lại toàn bộ, dừng dashboard/CLI trước,
đợi goal kết thúc rồi Ctrl+C ở terminal showcase. Không reset Gazebo
riêng khi Nav2 đang chạy để tránh lệch đồng hồ và TF.

## 5. Các tùy chọn và khắc phục lỗi

Thử môi trường tĩnh:
```bash
ros2 launch "$PWD/office_showcase.launch.py" dynamic:=false
```

Nếu muốn tự chạy Navigation ở terminal riêng:
```bash
ros2 launch "$PWD/office_showcase.launch.py" navigation:=false
```
Sau đó chạy `navigation_final.launch.py` như giai đoạn 1.

Nếu khay/kiện hàng hoặc plugin state gây lỗi, vẫn có thể chạy màu trạm với
```bash
ros2 launch "$PWD/office_showcase.launch.py" cargo:=false
```
Chế độ này không thêm plugin state, không tạo model kiện hàng và không
chạy cargo_visual. Hoặc dùng launch `office_final.launch.py` nguyên bản.

Kiểm tra trạng thái kiện hàng:
```bash
ros2 topic echo /cargo_visual/state std_msgs/msg/String --qos-durability transient_local
ros2 service list | grep office_showcase
```

`WAIT_GAZEBO_STATE`: kiểm tra libgazebo_ros_state.so và tên service
trong ros2 service list. `POSE_NOT_CONFIRMED`: kiểm tra log Gazebo,
tên model office_demo_parcel và link waffle::base_link. Khi chạy chậm,
cần thử cả world tĩnh, kiểm tra camera và zoom vào robot để thấy kiện hàng.
Không sửa file map hoặc tắt speed_guard để xử lý lỗi hình ảnh.

## 6. Kiểm thử

```bash
python3 -m unittest discover -s tests -v
```
Thêm 9 bài test offline về XML world, collision bất biến, visual tray,
tâm trạm, cargo lifecycle, placement clearance, lỗi/hủy và fallback.
Nếu đã có Giai đoạn 3, tổng là 37 test; nếu chưa, tổng là 29 test.

Checklist chạy thật:
- [ ] Các trạm P1/P2/D1/D2/D3/R/H có màu và đúng vị trí.
- [ ] Robot có khay, không có kiện hàng trước khi gửi nhiệm vụ.
- [ ] P1 → D1 → H: kiện hàng xuất hiện tại P1, chuyển lên khay sau LOADED,
      nằm tại D1 sau DELIVERED và robot trở về trống.
- [ ] P2 → D2 → R: kiểm tra khi có vật cản động.
- [ ] Hủy trước khi nhận và khi đang mang; trạng thái hình ảnh đúng.
- [ ] Đóng toàn bộ bằng Ctrl+C và khởi động lại, không có hai Gazebo/Nav2.
- [ ] Đối chiếu scan, costmap và speed_guard với bản gốc; không có collision
      bổ sung do tray/parcel.

Môi trường chuẩn bị code chưa có ROS 2 / Gazebo Classic nên chưa chạy thật
service, robot, camera hoặc kiểm tra hình ảnh render. Kiểm thử offline xác
nhận cấu trúc SDF và logic chứ không phải nghiệm thu mô phỏng.

## 7. Commit

```bash
git add office_showcase.launch.py showcase_scene.py cargo_visual.py tests/test_showcase.py HUONG_DAN_SHOWCASE.md
git commit -m "Add visual parcel and streamlined Gazebo showcase"
git push
```
