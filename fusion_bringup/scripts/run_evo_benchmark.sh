#!/usr/bin/env bash
set -euo pipefail

echo "Configure EVO benchmark arguments here."
# ## Mô tả đề xuất

# `run_evo_benchmark.sh` là script chạy EVO để đánh giá và so sánh trajectory của Cartographer. 
# Script nhận một trajectory ground truth và một hoặc nhiều trajectory ước lượng ở định dạng TUM; 
# sau đó tính APE/RPE cho từng phương án so với cùng ground truth.

# Các phương án dự kiến gồm Baseline (LiDAR-only), 5A và 5B. 
# Việc chạy từng cấu hình và xuất trajectory TUM được thực hiện riêng. 
# Script benchmark chỉ nhận các file đã có.

# ## Yêu cầu

# ### Đầu vào

# - Một file ground truth TUM (từ các dataset)
# - Một hoặc nhiều file trajectory ước lượng TUM, mỗi file đi kèm nhãn phương án, 
# ví dụ `baseline`, `5a`, `5b`.
# - Không cần nhập số lượng trajectory riêng; script tự xác định từ danh sách truyền vào.
# - Các file phải thuộc cùng dataset, dùng timestamp và đơn vị tương thích.
# - Có thể chọn thư mục lưu kết quả; nếu không chỉ định thì dùng thư mục đầu ra mặc định.

# Giao diện có thể theo dạng:

# ```bash
# ./run_evo_benchmark.sh \
#   --ground-truth data/ground_truth.tum \
#   --trajectory baseline=data/baseline.tum \
#   --trajectory 5a=data/5a.tum \
#   --trajectory 5b=data/5b.tum \
#   --output-dir results/
# ```

# ### Xử lý

# - Kiểm tra EVO đã được cài đặt và các file đầu vào tồn tại, đọc được, không rỗng.
# - Với từng trajectory ước lượng, chạy `evo_ape` và `evo_rpe` so với **cùng một ground truth**.
# - Dùng cùng thiết lập căn chỉnh và tính toán cho mọi phương án để kết quả công bằng.
# - Nếu đầu vào sai hoặc lệnh EVO thất bại, thông báo lỗi rõ ràng và trả về mã lỗi khác 0.

# ### Đầu ra

# - Bảng tổng hợp chỉ số APE/RPE cho từng phương án, có thể lưu dưới dạng CSV 
# - Biểu đồ quỹ đạo chung: ground truth và các phương án trên cùng một đồ thị.
# - Biểu đồ sai số APE/RPE theo thời gian để xem sai số thay đổi như thế nào. (xuất ra biểu đồ cho từng cái)
# - Lưu các biểu đồ và kết quả EVO trong thư mục đầu ra.

# **Phạm vi:** Script này không chạy Cartographer, phát rosbag hay xuất trajectory. 
# Các bước đó diễn ra trước; `export_trajectory_tum.py` dùng để xuất trajectory TUM. 