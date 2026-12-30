#!/usr/bin/env python3
"""Publish an aligned, clock-synchronized ground-truth trajectory for RViz.

OpenLORIS bags carry ground truth on ``/gt`` as ``tf2_msgs/TFMessage`` in the
separate ``gt_map`` frame, and the prepared replay bags do not carry ``/gt``
at all.  This helper bridges that gap for RViz visualization:

1. Loads a ground-truth TUM file (``gt_map``) and a reference SLAM TUM file
   (Cartographer ``map`` frame).
2. Fits a 2D rigid transform ``gt_map -> map`` using timestamp-associated
   poses.
3. Subscribes to ``/clock`` and publishes the transformed trajectory as a
   ``nav_msgs/Path`` (default ``/gt_path``) in the ``map`` frame, growing in
   sync with rosbag playback.

Example:
    ros2 run fusion_bringup publish_gt_path.py \
        --gt-tum ~/Datasets/openloris/groundtruth/corridor1-2.tum \
        --ref-tum ~/Datasets/openloris/results/corridor1-2/corridor1-2_sequential.tum

This is a visualization aid: the reference trajectory is only used to find
the rigid transform between the two coordinate frames.  Use evo for metrics.
"""

import argparse
import math
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock


def load_tum(path):
    """Load timestamp tx ty tz qx qy qz qw rows from a TUM trajectory file."""
    rows = []
    with open(path, "r", encoding="utf-8") as stream:
        for line in stream:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            fields = line.split()
            if len(fields) < 8:
                continue
            try:
                rows.append([float(value) for value in fields[:8]])
            except ValueError:
                continue
    if len(rows) < 3:
        raise ValueError("Trajectory '{}' has too few valid TUM poses.".format(path))
    rows.sort(key=lambda row: row[0])
    return np.asarray(rows, dtype=np.float64)


def yaw_from_quaternions(quaternions):
    x = quaternions[:, 0]
    y = quaternions[:, 1]
    z = quaternions[:, 2]
    w = quaternions[:, 3]
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def interpolate_xy(times, xy, t, max_dt):
    index = int(np.searchsorted(times, t))
    if index <= 0 or index >= len(times):
        return None
    t0 = times[index - 1]
    t1 = times[index]
    if t1 <= t0 or (t - t0) > max_dt or (t1 - t) > max_dt:
        return None
    alpha = (t - t0) / (t1 - t0)
    return xy[index - 1] * (1.0 - alpha) + xy[index] * alpha


def fit_se2(source, target):
    """Fit R, t such that R @ source_i + t ~= target_i (2D rigid, no scale)."""
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    source_centered = source - source_center
    target_centered = target - target_center
    cos_term = np.sum(
        target_centered[:, 0] * source_centered[:, 0]
        + target_centered[:, 1] * source_centered[:, 1]
    )
    sin_term = np.sum(
        target_centered[:, 1] * source_centered[:, 0]
        - target_centered[:, 0] * source_centered[:, 1]
    )
    yaw = math.atan2(sin_term, cos_term)
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    rotation = np.array(
        [[cos_yaw, -sin_yaw], [sin_yaw, cos_yaw]], dtype=np.float64
    )
    translation = target_center - rotation @ source_center
    return yaw, translation, rotation


def float_to_stamp(timestamp):
    seconds = int(math.floor(timestamp))
    nanoseconds = int(round((timestamp - seconds) * 1e9))
    if nanoseconds >= 1_000_000_000:
        seconds += 1
        nanoseconds -= 1_000_000_000
    elif nanoseconds < 0:
        seconds -= 1
        nanoseconds += 1_000_000_000
    return Time(sec=seconds, nanosec=nanoseconds)


def align_trajectory(gt_path, ref_path, max_dt):
    gt = load_tum(gt_path)
    reference = load_tum(ref_path)

    gt_times = gt[:, 0]
    gt_xy = gt[:, 1:3]
    matched_gt = []
    matched_ref = []
    for timestamp, ref_xy in zip(reference[:, 0], reference[:, 1:3]):
        gt_xy_interpolated = interpolate_xy(gt_times, gt_xy, timestamp, max_dt)
        if gt_xy_interpolated is None:
            continue
        matched_gt.append(gt_xy_interpolated)
        matched_ref.append(ref_xy)

    if len(matched_gt) < 3:
        raise RuntimeError(
            "Could not associate enough reference poses with '{}' "
            "(max_dt={} s, associated={}).".format(gt_path, max_dt, len(matched_gt))
        )

    matched_gt = np.asarray(matched_gt, dtype=np.float64)
    matched_ref = np.asarray(matched_ref, dtype=np.float64)
    align_yaw, align_translation, align_rotation = fit_se2(
        matched_gt, matched_ref
    )
    aligned_matched = (align_rotation @ matched_gt.T).T + align_translation
    residuals = np.linalg.norm(aligned_matched - matched_ref, axis=1)
    xy_rmse = float(np.sqrt(np.mean(residuals * residuals)))

    aligned_gt_xy = (align_rotation @ gt_xy.T).T + align_translation
    aligned_gt_yaw = yaw_from_quaternions(gt[:, 4:8]) + align_yaw
    stats = {
        "gt_count": len(gt),
        "associated": len(matched_gt),
        "align_yaw_deg": math.degrees(align_yaw),
        "translation": align_translation,
        "xy_rmse": xy_rmse,
    }
    return gt, aligned_gt_xy, aligned_gt_yaw, stats


class GtPathPublisher(Node):
    def __init__(self, times, poses, frame_id, path_topic, clock_topic, period):
        super().__init__("gt_path_publisher")
        self._times = times
        self._poses = poses
        self._frame_id = frame_id
        self._period = max(period, 0.0)
        self._last_count = 0
        self._last_publish_time = None
        self._full_logged = False

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._publisher = self.create_publisher(Path, path_topic, qos)
        # ros2 bag play publishes /clock with rclcpp::ClockQoS() (best effort).
        # A best-effort subscription is compatible with both best-effort and
        # reliable clock publishers.
        clock_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._clock_subscription = self.create_subscription(
            Clock, clock_topic, self._on_clock, clock_qos
        )

    def _on_clock(self, msg):
        now = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        count = int(np.searchsorted(self._times, now, side="right"))
        if count <= 0 or count == self._last_count:
            return

        is_complete = count >= len(self._times)
        if (
            not is_complete
            and self._last_publish_time is not None
            and (now - self._last_publish_time) < self._period
        ):
            return

        path = Path()
        path.header.stamp = msg.clock
        path.header.frame_id = self._frame_id
        path.poses = self._poses[:count]
        self._publisher.publish(path)
        self._last_count = count
        self._last_publish_time = now

        if is_complete and not self._full_logged:
            self._full_logged = True
            self.get_logger().info(
                "Published complete aligned ground-truth path ({} poses).".format(
                    len(self._poses)
                )
            )


def build_poses(gt, aligned_xy, aligned_yaw, frame_id):
    poses = []
    for index in range(len(gt)):
        pose = PoseStamped()
        pose.header.stamp = float_to_stamp(float(gt[index, 0]))
        pose.header.frame_id = frame_id
        pose.pose.position.x = float(aligned_xy[index, 0])
        pose.pose.position.y = float(aligned_xy[index, 1])
        pose.pose.position.z = 0.0
        half_yaw = float(aligned_yaw[index]) * 0.5
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(half_yaw)
        pose.pose.orientation.w = math.cos(half_yaw)
        poses.append(pose)
    return poses


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Publish aligned ground-truth TUM trajectory on /gt_path, synchronized to /clock."
    )
    parser.add_argument("--gt-tum", required=True, help="Ground-truth TUM file (gt_map frame).")
    parser.add_argument("--ref-tum", required=True, help="Reference SLAM TUM file (map frame).")
    parser.add_argument("--path-topic", default="/gt_path", help="Output nav_msgs/Path topic.")
    parser.add_argument("--clock-topic", default="/clock", help="Simulation clock topic.")
    parser.add_argument("--frame-id", default="map", help="RViz frame for the aligned path.")
    parser.add_argument(
        "--period",
        type=float,
        default=0.1,
        help="Minimum simulated-time interval between Path updates (s).",
    )
    parser.add_argument(
        "--align-max-dt",
        type=float,
        default=0.05,
        help="Maximum timestamp gap for GT/SLAM association (s).",
    )
    args, ros_args = parser.parse_known_args(argv)

    gt, aligned_xy, aligned_yaw, stats = align_trajectory(
        args.gt_tum, args.ref_tum, args.align_max_dt
    )
    poses = build_poses(gt, aligned_xy, aligned_yaw, args.frame_id)

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = GtPathPublisher(
        gt[:, 0],
        poses,
        args.frame_id,
        args.path_topic,
        args.clock_topic,
        args.period,
    )
    logger = node.get_logger()
    logger.info(
        "Aligned gt_map -> {}: yaw={:.3f} deg, translation=({:.3f}, {:.3f}) m, "
        "associated={}/{} poses, xy_rmse={:.3f} m".format(
            args.frame_id,
            stats["align_yaw_deg"],
            stats["translation"][0],
            stats["translation"][1],
            stats["associated"],
            stats["gt_count"],
            stats["xy_rmse"],
        )
    )
    logger.info(
        "Publishing {} GT poses on {} (frame '{}', clock topic '{}').".format(
            len(poses), args.path_topic, args.frame_id, args.clock_topic
        )
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
