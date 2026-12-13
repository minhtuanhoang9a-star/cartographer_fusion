#!/usr/bin/env python3
"""Placeholder for plotting visual and lidar residuals."""
# Dưới đây là bản yêu cầu đề xuất cho `plot_dry_run_residuals.py`. Đây là **đặc tả**, chưa phải phần code đã triển khai.

# ## Mục đích

# Vẽ biểu đồ đối chiếu chuyển động theo trục đứng `z` do Visual và LiDAR ước lượng trong Phase 3. Mục tiêu là kiểm tra hai nguồn có nhất quán hay không, và phát hiện độ lệch hoặc drift.

# ## Đầu vào dữ liệu — chưa chốt

# Cần có hai chuỗi dữ liệu `z_vis` và `z_lidar`, được ghép theo cùng thời điểm hoặc cùng khoảng chuyển động.

# **Nguồn có thể lấy `z_vis`:**
# - Topic `/visual_constraints` do ORB-SLAM3 ROS wrapper phát. Thông điệp có timestamp, cặp keyframe và `relative_pose.position.z`.
# - Tuy nhiên, giá trị trong thông điệp còn ở hệ tọa độ camera. Để so sánh đúng, cần chuyển nó sang hệ tracking/base như trong `visual_constraint_adapter.cpp`. Log hiện tại chưa ghi `z` cho mọi constraint, nên có thể cần bổ sung log hoặc đọc trực tiếp dữ liệu ROS bag.

# **Nguồn có thể lấy `z_lidar`:**
# - Pose Cartographer từ `tracked_pose` hoặc `/tf`, rồi tính thay đổi `z` giữa hai thời điểm tương ứng.
# - Pose/odometry từ một lần chạy LiDAR-only, hoặc trajectory tham chiếu/ground truth.
# - Nguồn cụ thể **chưa chốt**. Không nên mặc định dùng pose của Cartographer khi đang fusion với Visual làm đối chứng độc lập; đồng thời cần kiểm tra vì Cartographer 2D có thể không cung cấp chuyển động `z` có ý nghĩa.

# Trước khi vẽ, hai nguồn phải dùng **cùng đơn vị (m), hệ tọa độ và khoảng thời gian**. Cần xác định rõ `z` là độ cao tuyệt đối hay độ dịch chuyển tương đối; với dữ liệu visual hiện có, độ dịch chuyển giữa hai keyframe có vẻ phù hợp hơn.

# ## Kết quả cần có

# - Biểu đồ `z_vis` và `z_lidar` theo thời gian hoặc keyframe.
# - Biểu đồ residual `z_vis - z_lidar`; giá trị gần 0 cho thấy hai nguồn gần khớp.
# - Hiển thị nhãn, đơn vị, nguồn dữ liệu và thông tin ghép mẫu.
# - Báo rõ số mẫu không ghép được hoặc dữ liệu không hợp lệ; không ghép tùy tiện các mẫu lệch thời gian.

# **Điểm cần quyết định trước khi code:** chọn nguồn `z_lidar` cụ thể và xác nhận `z` cần so sánh là độ cao tuyệt đối hay độ dịch chuyển giữa các keyframe.