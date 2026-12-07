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
