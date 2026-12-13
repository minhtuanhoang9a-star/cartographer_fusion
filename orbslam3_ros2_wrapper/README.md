# Build & chạy ORB-SLAM3 thật trong workspace fusion

Tài liệu ngắn gọn để dựng lại và kiểm chứng nhánh `orbslam3_core` (ORB-SLAM3 đã
vendor) → `orbslam3_ros2_wrapper` → `/visual_constraints` → Cartographer.

## 1. Thứ tự build (bắt buộc)

`orbslam3_core` **không phải** package ROS 2 (có `COLCON_IGNORE`), phải build
trước bằng script riêng. Wrapper ở chế độ thật (`USE_MOCK_ORBSLAM3=OFF`, mặc
định) sẽ báo lỗi cấu hình nếu chưa có `lib/libORB_SLAM3.so`.

```bash
cd ~/cartographer_fusion/src/orbslam3_core
./build.sh                     # DBoW2, g2o, Sophus, ORB_SLAM3 (chỉ target lib)

cd ~/cartographer_fusion
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
    visual_constraint_msgs cartographer cartographer_ros \
    orbslam3_ros2_wrapper fusion_bringup \
    --cmake-force-configure \
    --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DUSE_MOCK_ORBSLAM3=OFF
```

Mock (không cần ORB-SLAM3 thật, dùng cho unit test thuần ROS):

```bash
colcon build --packages-select orbslam3_ros2_wrapper \
    --cmake-args -DUSE_MOCK_ORBSLAM3=ON
```

## 2. Cảnh báo `LD_LIBRARY_PATH`

Nếu máy còn trỏ tới bản ORB-SLAM3 cũ (ví dụ `~/V-SLAM/ORB_SLAM3/lib`), loader sẽ
lấy `libDBoW2.so` cũ (build với OpenCV 4.6) đè lên bản vendored (OpenCV 4.5.x của
Humble) và gây lỗi ABI. Kiểm tra:

```bash
ldd install/orbslam3_ros2_wrapper/lib/orbslam3_ros2_wrapper/stereo_node \
  | grep -E "ORB|DBoW2|g2o|opencv_core"
```

Chỉ được thấy đường dẫn trong `src/orbslam3_core/...` và
`/usr/lib/x86_64-linux-gnu/libopencv_*.so.4.5d`. Nếu không, bỏ các mục cũ khỏi
`LD_LIBRARY_PATH` trước khi chạy.

## 3. Cấu hình ORB-SLAM3

Ba file dưới `fusion_bringup/config/orbslam3/` là **calibration tham chiếu**,
phải thay bằng thông số camera thật của robot:

| File | Nguồn tham chiếu |
|---|---|
| `stereo.yaml` | TUM-VI stereo fisheye (`KannalaBrandt8`, overlap 0–511) |
| `rgbd.yaml` | TUM RGB-D `fr1` |
| `mono_imu.yaml` | EuRoC MAV (mono + IMU) |

Các tham số detect-only là ROS parameter, không nằm trong file ORB-SLAM3:

```bash
detect_only_loop_closing:=true   # loop chỉ báo cáo, không sửa map nội bộ
cooldown_keyframes:=15           # khoảng KeyFrame tối thiểu giữa 2 LOOP_CLOSURE
```

`vocab_path` mặc định trỏ `~/cartographer_fusion/src/orbslam3_core/Vocabulary/ORBvoc.txt`.

## 4. Chạy

```bash
source install/setup.bash
ros2 launch fusion_bringup fusion_stereo.launch.py mode:=sequential use_sim_time:=true
# hoặc fusion_rgbd.launch.py / fusion_mono_imu.launch.py
```

Kiểm tra đầu ra:

```bash
ros2 bag record -o /tmp/vc /visual_constraints
ros2 bag info /tmp/vc
```

## 5. Kết quả smoke test (TUM-VI `corridor1_512_16`, stereo thật)

- `libORB_SLAM3.so` + `libDBoW2.so` + `libg2o.so` build sạch (`build.sh`, exit 0).
- Node stereo nạp `ORBvoc.txt`, khởi tạo map và phát `SEQUENTIAL` thật:
  `kf 1→2`, `2→3`, … với `t = (-0.28, -0.07, 0.10)` (mét, hệ camera).
- Ghi bag 100 frame → nhận 7 bản tin `VisualConstraint`, `header.stamp == stamp_j`,
  `map_id`/`keyframe_id` tăng đơn điệu.
- Test C++ độc lập (không ROS, link trực tiếp `libORB_SLAM3.so`) chạy 500 frame
  liên tiếp: 16 cạnh `SEQUENTIAL`, không crash → xác nhận biên ABI Eigen/Sophus sạch.

## 6. Hạn chế đã biết

- **Mất track rồi relocalize có thể segfault trong `ORBmatcher::SearchByProjection`
  (lỗi nội bộ ORB-SLAM3, tái hiện cả khi không có ROS).** Điều kiện: bỏ frame
  (publish nhanh hơn tốc độ xử lý) hoặc phát lại timestamp cũ. Vì vậy:
  - Publish không nhanh hơn năng lực xử lý (TUM-VI 512×512 ≈ 80 ms/frame trên máy
    tham chiếu).
  - Không publish lại chuỗi timestamp đã xử lý trong cùng một tiến trình.
- Detect-only chỉ báo `LOOP_CLOSURE` sau khi Sim3 được chấp nhận; pha áp loop
  thuộc Phase 5A/5B phía Cartographer.

## 7. Bag M2DGR-style (Livox + RealSense RGB-D)

Các bag `Corridor01` / `Dark03` (robot GAEA) khác TUM-VI ở 4 điểm: là **ROS 1**,
LiDAR là **Livox `CustomMsg`**, ảnh chỉ có bản **`compressed`**, và **không có
`/tf`**. Pipeline cần tiền xử lý một lần:

```bash
# ROS 1 .bag hoặc ROS 2 bag dir -> bag ROS 2 sạch (chỉ /scan + ảnh nén)
python3 src/fusion_bringup/scripts/prepare_livox_bag.py \
    --src ~/Downloads/Corridor01.bag \
    --dst ~/Datasets/M3DGR/Corridor01_prepared \
    --zmin -0.4 --zmax 1.5 --rmax 12
```

Script đăng ký `livox_ros_driver2/msg/CustomMsg` với `rosbags` (đọc được cả
ROS 1 packed và ROS 2 CDR), chiếu point cloud sang `/scan` 720 tia, và copy
nguyên vẹn ảnh màu + depth nén. Chạy `--dry-run` trước để xem thống kê.

Chạy toàn bộ pipeline bằng một lệnh (tự convert bag nếu chưa có):

```bash
src/fusion_bringup/scripts/replay_corridor01.sh sequential ~/Downloads/Corridor01.bag
# tương đương thủ công:
unset LD_LIBRARY_PATH
ros2 launch fusion_bringup fusion_livox_rgbd.launch.py \
    bag_path:=$HOME/Datasets/M3DGR/Corridor01_prepared mode:=sequential
```

Launch tự tạo static TF `base_link -> camera_optical_frame` (chỉ rotation
optical, translation = 0), giải nén 2 topic ảnh bằng `image_transport
republish`, chờ 15 s cho `ORBvoc.txt` rồi mới play bag, và tự tắt khi bag hết.

Kết quả kiểm chứng trên `Corridor01` (replay **toàn bộ** 404 s, 640×480):

- `/scan` 10 Hz (4039 scan), 720 tia, ~715 tia hợp lệ, range trung vị 1.5–1.8 m.
- ORB-SLAM3 RGB-D phát **791** `SEQUENTIAL` constraint, timestamp `stamp_j` tăng
  đơn điệu, `frame_id=camera_optical_frame`, `covisible_points` trung vị 226.
- `optimization_problem_2d` log `applied=776 pending=0 dropped=0` → constraint
  thực sự vào Ceres (chỉ 2 cạnh bị cổng planar/translation loại).
- `/map` cập nhật 1 Hz; bản đồ lớn dần tới ~381×526 ô (5 cm/ô, ~48 m² free).
- Bag hết → launch tự `Shutdown()`, return code 0; không node lõi nào crash.
- Đã biết: `image_transport republish` của Humble **segfault lúc teardown**
  (`signal_handler` → `[ros2run]: Segmentation fault`), kể cả khi chạy tay
  không có dữ liệu. Đây là lỗi của node stock, xảy ra *sau* khi đã xử lý xong
  toàn bộ ảnh; `ros2 launch` vẫn trả 0 và kết quả fusion không bị ảnh hưởng.
- Tracking đứt 11 lần nên ORB-SLAM3 tạo `map_id` 0..10; nhánh map-merge bị
  chặn bởi `detect_only_loop_closing` (chỉ in `*Merge detected`, không sửa
  map nội bộ). Đây là hạn chế của cảnh hành lang ít texture, không phải lỗi
  tích hợp.

`Dark03` chạy được nhưng ảnh rất tối (mean 6/255) nên constraint thưa; dùng
`Corridor01` để đánh giá chất lượng fusion.
