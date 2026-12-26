# Giai đoạn 2 – Giao hàng tự động giữa các phòng

Tính năng mở rộng cho **ROS 2 Humble / Gazebo Classic / TurtleBot3 Waffle**.
Giữ nguyên bản đồ 6 phòng, AMCL, A*, DWB, speed_guard, logic nhường đường của
repository ngày 25/12/2026. Không cần biên dịch workspace mới; các node vẫn là
script Python chạy bằng môi trường ROS 2 hiện có.

## 1. Chức năng

Một lần gọi `delivery_manager.py` thực hiện một nhiệm vụ:
1. Chờ Nav2 và AMCL active; chờ /clock và TF map → base_link có dữ liệu.
2. Gửi goal đến điểm lấy hàng thông qua action `/navigate_to_pose`.
3. Khi Nav2 trả SUCCEEDED, mô phỏng nhận hàng bằng khoảng chờ 2 giây mô phỏng.
4. Gửi goal đến phòng giao hàng. Khi tới nơi, mô phỏng bàn giao trong 2 giây.
5. Quay về vị trí xuất phát (mặc định), lễ tân hoặc kết thúc tại đích.

Đây là mô phỏng logic giao nhận, **chưa gắn kiện hàng vật lý lên robot**.
Không phát trực tiếp /cmd_vel, không thay đổi AMCL pose và không chạy song song
nhiều nhiệm vụ. Không dùng Nav2 Goal trong RViz hay chạy run_goals.py trong
lúc nhiệm vụ đang hoạt động.

## 2. Địa điểm hỗ trợ

| Loại | ID | Phòng | Tọa độ (m) |
|---|---|---|---|
| Lấy | printing | Phòng in | (-1.0, 4.65) |
| Lấy | archive | Phòng lưu trữ | (-1.0, -4.65) |
| Giao | admin | Phòng hành chính | (-8.1, 4.5) |
| Giao | meeting | Phòng họp | (8.3, 4.5) |
| Giao | staff | Phòng nhân viên | (8.3, -4.5) |
| Về | home | Điểm xuất phát | (-9.5, 0.0) |
| Về | reception | Lễ tân | (-8.0, -4.5) |
| Về | none | Không quay lại | — |

Toàn bộ pose (x, y, yaw) lấy từ `final_layout.py`, không đặt lại tọa độ
thủ công. Các điểm trạm đã nằm trong world cuối kỳ.

## 3. Khởi chạy

Mở Ubuntu, cd đến thư mục repo mới, chạy các terminal độc lập. Có thể dùng
world tĩnh (`dynamic:=false`) lần đầu để kiểm tra chu trình giao hàng, sau đó
thử world động (`dynamic:=true`).

### Terminal 1 – Gazebo

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch "$PWD/office_final.launch.py" dynamic:=true adaptive:=true
```

### Terminal 2 – Nav2 và RViz

Tại thư mục repo:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch "$PWD/navigation_final.launch.py"
```

Đợi Gazebo spawn robot, Nav2 active và robot hiện đúng vị trí trong RViz.
Nếu định vị chưa đúng, dùng 2D Pose Estimate như hướng dẫn cuối kỳ, rồi
đợi ổn định trước khi gửi nhiệm vụ.

### Terminal 3 – nhiệm vụ giao hàng

Tại thư mục repo:

```bash
source /opt/ros/humble/setup.bash
python3 delivery_manager.py --list
python3 delivery_manager.py --pickup printing --dropoff admin
```

Ví dụ từ phòng lưu trữ đến phòng họp rồi về lễ tân:

```bash
python3 delivery_manager.py --pickup archive --dropoff meeting --return-to reception
```

Ví dụ giao đến phòng nhân viên và không quay về:

```bash
python3 delivery_manager.py --pickup printing --dropoff staff --return-to none
```

Có thể chỉnh thời gian mô phỏng nhận/giao với `--handling-seconds 3`.
`--goal-timeout 300` là thời gian tối đa **theo đồng hồ thực** cho mỗi leg;
`--nav-ready-timeout 90` cho thời gian chờ Nav2. Xem toàn bộ tùy chọn bằng
`python3 delivery_manager.py --help`.

Sau khi một lệnh hoàn thành, có thể chạy lệnh mới mà không restart Gazebo/Nav2.
Không chạy hai lệnh delivery_manager cùng lúc.

### Terminal 4 – theo dõi trạng thái (tùy chọn)

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /delivery/status std_msgs/msg/String --qos-durability transient_local
```

Topic phát JSON gồm state, carrying, target, target_name, pickup, dropoff,
return_to, detail, sim_time_s. Nó dùng QoS reliable/transient-local để một
subscriber tương thích có thể nhận trạng thái cuối trong khi node còn chạy.
Sau khi CLI kết thúc, trạng thái cuối được lưu ở log terminal (topic không
phải hệ thống lưu lịch sử nhiệm vụ). Mỗi nhiệm vụ là một lần gọi CLI riêng.

## 4. Các trạng thái

| State | Ý nghĩa |
|---|---|
| WAITING_NAV2 | Đợi hệ điều hướng sẵn sàng |
| GOING_TO_PICKUP | Robot đang đi đến nơi lấy hàng |
| LOADING / LOADED | Đang nhận / đã nhận (mô phỏng) |
| GOING_TO_DROPOFF | Đang đi giao hàng |
| UNLOADING / DELIVERED | Đang bàn giao / đã giao thành công (mô phỏng) |
| RETURNING | Đang đi về điểm quay lại |
| COMPLETED | Toàn bộ nhiệm vụ hoàn tất |
| FAILED | Lỗi, dừng chuỗi nhiệm vụ; không gửi goal tiếp theo |
| CANCELED | Goal đã kết thúc sau khi hủy hoặc bị hủy |

Nếu Ctrl+C khi chạy, node thử hủy goal đang hoạt động và đợi trạng thái kết
thúc. Nếu không xác nhận được, log ghi cảnh báo và dừng chuỗi nhiệm vụ; kiểm
tra Nav2/RViz, không gửi goal tiếp theo cho tới khi xác nhận robot đã dừng.
Không dùng nhiều client gửi goal đồng thời. Nếu robot kẹt, kiểm tra
/speed_guard/state, costmap, localization và log Nav2 như trước.

## 5. Kiểm thử

```bash
python3 -m unittest discover -s tests -v
```

Các test mới kiểm tra tọa độ trạm, toàn bộ 18 tổ hợp lựa chọn điểm lấy/điểm
giao/điểm quay lại, trình tự trạng thái, tải hàng logic, lỗi từng giai đoạn,
hủy và không tự chạy goal tiếp theo khi thất bại. Chạy test offline không cần
ROS; test cũ vẫn chạy cùng.

Checklist nghiệm thu trên Gazebo:
- [ ] Tĩnh: printing → admin → home, quan sát đủ các trạng thái.
- [ ] Động: archive → meeting → reception, quan sát người/xe đẩy.
- [ ] Đích không quay lại: printing → staff → none.
- [ ] Hủy khi robot đang đi, xác nhận Nav2 kết thúc goal và không gửi goal mới.
- [ ] Tạo nhiệm vụ tiếp nối mà không đặt lại pose.
- [ ] Kiểm tra `/speed_guard/state` trong suốt quá trình.

Môi trường chuẩn bị code không có ROS 2 / Gazebo; mới xác minh offline, chưa
có kết quả điều hướng thực và chưa nghiệm thu va chạm hoặc thời gian giao hàng.

## 6. Các file thêm vào repo

- `delivery_logic.py`: logic nhiệm vụ độc lập ROS.
- `delivery_manager.py`: client Nav2, trạng thái, lựa chọn điểm, hủy/timeout.
- `tests/test_delivery.py`: kiểm thử logic.
- `HUONG_DAN_GIAO_HANG.md`: hướng dẫn này.

Giữ nguyên các file còn lại từ repository đã gửi. Sau khi kiểm thử mô phỏng
trên máy, có thể commit 4 file vào repo hiện tại.
