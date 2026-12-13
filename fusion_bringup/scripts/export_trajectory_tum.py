#!/usr/bin/env python3
"""Placeholder for exporting a Cartographer trajectory in TUM format."""
"""Xuất trajectory của Cartographer sang định dạng TUM thông qua service trajectory_query.

Mỗi dòng đầu ra: timestamp tx ty tz qx qy qz qw
File có thể dùng trực tiếp với EVO (evo_ape tum / evo_rpe tum ...).

Ví dụ:
    ros2 run <pkg> export_trajectory_tum.py --trajectory-id 0 --output traj.tum
    python3 export_trajectory_tum.py --trajectory-id 0 --output traj.tum --service /trajectory_query
"""

import argparse
import math
import os
import sys
import tempfile

import rclpy
from rclpy.node import Node

from cartographer_ros_msgs.srv import TrajectoryQuery

# Sai số cho phép của độ dài quaternion so với 1.0 (quaternion lệch hơn mức này coi là không hợp lệ).
QUAT_NORM_TOLERANCE = 1e-2
STATUS_OK = 0  # cartographer_ros_msgs/StatusCode.OK


class TrajectoryExporter(Node):
    def __init__(self, service_name: str):
        super().__init__("export_trajectory_tum")
        self._client = self.create_client(TrajectoryQuery, service_name)
        self._service_name = service_name

    def query(self, trajectory_id: int, timeout: float):
        if not self._client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(
                f"Service '{self._service_name}' không khả dụng sau {timeout:.1f}s. "
                "Kiểm tra Cartographer đã chạy chưa và tên/namespace của service "
                "(ros2 service list | grep trajectory_query)."
            )

        request = TrajectoryQuery.Request()
        request.trajectory_id = trajectory_id
        future = self._client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)

        if not future.done():
            raise RuntimeError(f"Hết thời gian chờ phản hồi từ service '{self._service_name}'.")
        if future.exception() is not None:
            raise RuntimeError(f"Gọi service thất bại: {future.exception()}")

        response = future.result()
        if response.status.code != STATUS_OK:
            raise RuntimeError(
                f"Service trả lỗi (code={response.status.code}): {response.status.message}"
            )
        return response.trajectory


def build_tum_lines(poses):
    """Lọc pose hợp lệ và trả về (danh sách dòng TUM, số pose bị bỏ qua)."""
    lines = []
    skipped = 0
    last_stamp = None  # (sec, nanosec) của pose đã ghi gần nhất

    for idx, ps in enumerate(poses):
        stamp = ps.header.stamp
        stamp_key = (int(stamp.sec), int(stamp.nanosec))
        p = ps.pose.position
        q = ps.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)

        if not all(math.isfinite(v) for v in values):
            print(f"[WARN] Bỏ pose #{idx}: chứa NaN/vô cực.", file=sys.stderr)
            skipped += 1
            continue

        norm = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
        if norm < 1e-9 or abs(norm - 1.0) > QUAT_NORM_TOLERANCE:
            print(f"[WARN] Bỏ pose #{idx}: quaternion không hợp lệ (norm={norm:.6f}).",
                  file=sys.stderr)
            skipped += 1
            continue

        if last_stamp is not None and stamp_key <= last_stamp:
            print(f"[WARN] Bỏ pose #{idx}: timestamp không tăng dần "
                  f"({stamp_key[0]}.{stamp_key[1]:09d}).", file=sys.stderr)
            skipped += 1
            continue

        qx, qy, qz, qw = (q.x / norm, q.y / norm, q.z / norm, q.w / norm)
        # Ghép sec + nanosec dạng chuỗi để không mất độ chính xác do float.
        ts = f"{stamp_key[0]}.{stamp_key[1]:09d}"
        lines.append(
            f"{ts} {p.x:.9f} {p.y:.9f} {p.z:.9f} {qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f}\n"
        )
        last_stamp = stamp_key

    return lines, skipped


def write_atomic(path: str, lines):
    """Ghi qua file tạm rồi đổi tên để không để lại file dở dang nếu lỗi."""
    out_dir = os.path.dirname(os.path.abspath(path))
    os.makedirs(out_dir, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(dir=out_dir, prefix=".tum_", suffix=".tmp")
    try:
        with os.fdopen(fd, "w") as f:
            f.writelines(lines)
        os.replace(tmp_path, path)
    except BaseException:
        if os.path.exists(tmp_path):
            os.remove(tmp_path)
        raise


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Xuất trajectory Cartographer (service trajectory_query) sang định dạng TUM."
    )
    parser.add_argument("--trajectory-id", type=int, required=True,
                        help="ID trajectory cần truy vấn")
    parser.add_argument("--output", required=True, help="Đường dẫn file TUM đầu ra")
    parser.add_argument("--service", default="trajectory_query",
                        help="Tên service (mặc định: trajectory_query)")
    parser.add_argument("--timeout", type=float, default=10.0,
                        help="Thời gian chờ service, đơn vị giây (mặc định: 10)")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(rclpy.utilities.remove_ros_args(argv if argv is not None else sys.argv)[1:])

    rclpy.init()
    node = None
    try:
        node = TrajectoryExporter(args.service)
        poses = node.query(args.trajectory_id, args.timeout)

        if not poses:
            raise RuntimeError(
                f"Trajectory {args.trajectory_id} không có pose nào trong phản hồi của service."
            )

        lines, skipped = build_tum_lines(poses)
        if not lines:
            raise RuntimeError(
                f"Không có pose hợp lệ nào trong {len(poses)} pose nhận được."
            )

        try:
            write_atomic(args.output, lines)
        except OSError as e:
            raise RuntimeError(f"Không ghi được file '{args.output}': {e}") from e

        print(f"Đã xuất {len(lines)} pose (bỏ qua {skipped}/{len(poses)}).")
        print(f"File đầu ra: {os.path.abspath(args.output)}")
        return 0
    except RuntimeError as e:
        print(f"[ERROR] {e}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())