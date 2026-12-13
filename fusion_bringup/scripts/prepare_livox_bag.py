#!/usr/bin/env python3
"""Prepare a Livox ROS bag for the Cartographer / ORB-SLAM3 fusion pipeline.

The M2DGR-style ground-robot bags store the LiDAR as
``livox_ros_driver2/msg/CustomMsg`` (or the ROS 1 ``livox_ros_driver``
variant).  Neither Cartographer nor ``pointcloud_to_laserscan`` understands
that type, and ROS 2 cannot replay a ROS 1 bag at all.  This tool converts the
bag once, offline, into a clean ROS 2 bag containing only what the pipeline
needs:

  * ``/scan``                     -- 2D LaserScan generated from the Livox
                                    point cloud (height band + angular bins)
  * the original compressed colour and depth camera topics (copied verbatim)
  * optionally the ground-truth pose topic (copied verbatim)

Images stay compressed in the prepared bag; ``image_transport republish``
decompresses them at replay time.  That keeps the prepared bag small and
avoids decoding several thousand frames twice.

Examples
--------
ROS 1 source (Corridor01.bag)::

    python3 prepare_livox_bag.py \\
        --src ~/Downloads/Corridor01.bag \\
        --dst ~/Datasets/M3DGR/Corridor01_prepared \\
        --zmin -0.4 --zmax 1.5 --rmax 12

ROS 2 source (Dark03_humble)::

    python3 prepare_livox_bag.py \\
        --src ~/Datasets/M3DGR/Dark03_humble \\
        --dst ~/Datasets/M3DGR/Dark03_prepared

Only ``numpy`` and ``rosbags`` are required (``pip install rosbags``).
"""

from __future__ import annotations

import argparse
import shutil
import sys
import time
from pathlib import Path

import numpy as np

from rosbags.rosbag1 import Reader as Rosbag1Reader
from rosbags.rosbag2 import Reader as Rosbag2Reader
from rosbags.rosbag2 import Writer as Rosbag2Writer
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

# --------------------------------------------------------------------------
# Livox message definitions
# --------------------------------------------------------------------------
# Field-for-field copy of livox_ros_driver2/msg/CustomMsg.  Registering them
# with rosbags lets us deserialize both the ROS 1 (packed, no padding) and the
# ROS 2 (CDR, 4-byte padded) encodings correctly.

LIVOX_CUSTOM_POINT = """\
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""

LIVOX_CUSTOM_MSG = """\
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
CustomPoint[] points
"""

LIVOX_TYPE = "livox_ros_driver2/msg/CustomMsg"

DEFAULT_LIDAR_TOPIC = "/livox/mid360/lidar"
DEFAULT_IMAGE_TOPICS = [
    "/camera/color/image_raw/compressed",
    "/camera/aligned_depth_to_color/image_raw/compressedDepth",
]
DEFAULT_GT_TOPIC = "/vrpn_client_node/UGV/pose"

COPY_TYPES = {
    "sensor_msgs/msg/CompressedImage",
    "geometry_msgs/msg/PoseStamped",
}


def build_typestore(store):
    typestore = get_typestore(store)
    typestore.register(
        get_types_from_msg(LIVOX_CUSTOM_POINT, "livox_ros_driver2/msg/CustomPoint")
    )
    typestore.register(get_types_from_msg(LIVOX_CUSTOM_MSG, LIVOX_TYPE))
    return typestore


def open_reader(source: Path):
    """Return (reader_class, store) for a ROS 1 file/dir or a ROS 2 bag dir."""
    if source.is_file():
        if source.suffix == ".bag":
            return Rosbag1Reader, Stores.ROS1_NOETIC
        raise SystemExit(f"unsupported file (expected a .bag): {source}")

    if (source / "metadata.yaml").is_file():
        return Rosbag2Reader, Stores.ROS2_HUMBLE

    if any(source.glob("*.bag")):
        return Rosbag1Reader, Stores.ROS1_NOETIC

    raise SystemExit(
        f"{source} is neither a ROS 2 bag (no metadata.yaml) nor a ROS 1 bag"
    )


def to_nanoseconds(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def make_ros2_stamp(out_ts, ns: int):
    return out_ts.types["builtin_interfaces/msg/Time"](
        sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000
    )


def copy_compressed_image(out_ts, msg):
    header = out_ts.types["std_msgs/msg/Header"](
        stamp=make_ros2_stamp(out_ts, to_nanoseconds(msg.header.stamp)),
        frame_id=str(msg.header.frame_id),
    )
    return out_ts.types["sensor_msgs/msg/CompressedImage"](
        header=header,
        format=str(msg.format),
        data=np.asarray(msg.data, dtype=np.uint8),
    )


def copy_pose_stamped(out_ts, msg):
    header = out_ts.types["std_msgs/msg/Header"](
        stamp=make_ros2_stamp(out_ts, to_nanoseconds(msg.header.stamp)),
        frame_id=str(msg.header.frame_id),
    )
    pose_type = out_ts.types["geometry_msgs/msg/Pose"]
    point_type = out_ts.types["geometry_msgs/msg/Point"]
    quat_type = out_ts.types["geometry_msgs/msg/Quaternion"]
    pose = pose_type(
        position=point_type(
            x=float(msg.pose.position.x),
            y=float(msg.pose.position.y),
            z=float(msg.pose.position.z),
        ),
        orientation=quat_type(
            x=float(msg.pose.orientation.x),
            y=float(msg.pose.orientation.y),
            z=float(msg.pose.orientation.z),
            w=float(msg.pose.orientation.w),
        ),
    )
    return out_ts.types["geometry_msgs/msg/PoseStamped"](header=header, pose=pose)


class ScanBuilder:
    """Project Livox 3D points into a 2D LaserScan."""

    def __init__(self, out_ts, args):
        self.out_ts = out_ts
        self.zmin = args.zmin
        self.zmax = args.zmax
        self.rmin = args.rmin
        self.rmax = args.rmax
        self.bins = args.angle_bins
        self.frame = args.scan_frame
        self.increment = 2.0 * np.pi / self.bins

        self.scans = 0
        self.points_total = 0
        self.points_kept = 0
        self.rays_total = 0
        self.z_min_seen = np.inf
        self.z_max_seen = -np.inf

    def build(self, msg):
        n = len(msg.points)
        self.points_total += n

        if n == 0:
            ranges = np.full(self.bins, np.inf, dtype=np.float32)
        else:
            x = np.fromiter((p.x for p in msg.points), dtype=np.float32, count=n)
            y = np.fromiter((p.y for p in msg.points), dtype=np.float32, count=n)
            z = np.fromiter((p.z for p in msg.points), dtype=np.float32, count=n)

            self.z_min_seen = min(self.z_min_seen, float(z.min()))
            self.z_max_seen = max(self.z_max_seen, float(z.max()))

            r = np.hypot(x, y)
            keep = (z > self.zmin) & (z < self.zmax) & (r > self.rmin) & (r < self.rmax)
            self.points_kept += int(keep.sum())

            ranges = np.full(self.bins, np.inf, dtype=np.float32)
            if keep.any():
                angles = np.arctan2(y[keep], x[keep])
                idx = np.floor((angles + np.pi) / self.increment).astype(np.int64) % self.bins
                np.minimum.at(ranges, idx, r[keep])
                self.rays_total += int(np.isfinite(ranges).sum())

        self.scans += 1
        stamp = to_nanoseconds(msg.header.stamp)
        return self.out_ts.types["sensor_msgs/msg/LaserScan"](
            header=self.out_ts.types["std_msgs/msg/Header"](
                stamp=make_ros2_stamp(self.out_ts, stamp), frame_id=self.frame
            ),
            angle_min=float(-np.pi),
            angle_max=float(-np.pi + self.increment * (self.bins - 1)),
            angle_increment=float(self.increment),
            time_increment=0.0,
            scan_time=0.1,
            range_min=float(self.rmin),
            range_max=float(self.rmax),
            ranges=ranges,
            intensities=np.zeros(self.bins, dtype=np.float32),
        )


def parse_args(argv):
    ap = argparse.ArgumentParser(
        description="Convert a Livox bag into a clean ROS 2 fusion bag.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--src", required=True, type=Path, help="ROS 1 .bag file or ROS 2 bag dir")
    ap.add_argument("--dst", required=True, type=Path, help="output ROS 2 bag directory")
    ap.add_argument("--lidar-topic", default=DEFAULT_LIDAR_TOPIC)
    ap.add_argument(
        "--image-topic",
        action="append",
        default=None,
        help="compressed image topic to copy (repeatable); defaults to the D435i pair",
    )
    ap.add_argument(
        "--gt-topic",
        default=DEFAULT_GT_TOPIC,
        help="ground-truth PoseStamped topic to copy when present ('' to disable)",
    )
    ap.add_argument("--scan-topic", default="/scan")
    ap.add_argument("--scan-frame", default="base_link")
    ap.add_argument("--zmin", type=float, default=-0.4, help="keep points with z > zmin [m]")
    ap.add_argument("--zmax", type=float, default=1.5, help="keep points with z < zmax [m]")
    ap.add_argument("--rmin", type=float, default=0.25, help="minimum horizontal range [m]")
    ap.add_argument("--rmax", type=float, default=12.0, help="maximum horizontal range [m]")
    ap.add_argument("--angle-bins", type=int, default=720, help="360 deg / bins")
    ap.add_argument("--dry-run", action="store_true", help="report only, do not write")
    ap.add_argument("--overwrite", action="store_true", help="delete --dst if it exists")
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    args.image_topic = args.image_topic or list(DEFAULT_IMAGE_TOPICS)

    if not args.src.exists():
        raise SystemExit(f"source does not exist: {args.src}")

    reader_cls, store = open_reader(args.src)
    in_ts = build_typestore(store)
    out_ts = build_typestore(Stores.ROS2_HUMBLE)

    wanted = [args.lidar_topic] + args.image_topic
    if args.gt_topic:
        wanted.append(args.gt_topic)

    started = time.time()

    with reader_cls(args.src) as reader:
        conns = {c.topic: c for c in reader.connections if c.topic in wanted}
        missing = [t for t in wanted if t not in conns]
        for topic in missing:
            if topic == args.gt_topic:
                print(f"[info] optional ground-truth topic absent: {topic}")
            else:
                print(f"[warn] requested topic absent: {topic}")

        lidar_conn = conns.get(args.lidar_topic)
        image_conns = [conns[t] for t in args.image_topic if t in conns]
        gt_conn = conns.get(args.gt_topic) if args.gt_topic else None

        if lidar_conn is None:
            raise SystemExit(
                f"LiDAR topic {args.lidar_topic} not found; topics in bag: "
                + ", ".join(sorted(c.topic for c in reader.connections))
            )

        selected = [lidar_conn] + image_conns + ([gt_conn] if gt_conn else [])
        counts = {c.topic: 0 for c in selected}

        is_ros1 = reader_cls is Rosbag1Reader

        def deserialize(raw, msgtype):
            if is_ros1:
                return in_ts.deserialize_ros1(raw, msgtype)
            return in_ts.deserialize_cdr(raw, msgtype)

        dry_writer = None
        if not args.dry_run:
            if args.dst.exists():
                if not args.overwrite:
                    raise SystemExit(f"destination exists: {args.dst} (use --overwrite)")
                shutil.rmtree(args.dst)
            args.dst.parent.mkdir(parents=True, exist_ok=True)
            dry_writer = Rosbag2Writer(args.dst, version=8)
            dry_writer.open()

        builder = ScanBuilder(out_ts, args)
        out_conns = {}
        first_ts = None
        last_ts = None

        try:
            if dry_writer is not None:
                out_conns["scan"] = dry_writer.add_connection(
                    args.scan_topic, "sensor_msgs/msg/LaserScan", typestore=out_ts
                )
                for conn in image_conns:
                    out_conns[conn.topic] = dry_writer.add_connection(
                        conn.topic, "sensor_msgs/msg/CompressedImage", typestore=out_ts
                    )
                if gt_conn is not None:
                    out_conns[gt_conn.topic] = dry_writer.add_connection(
                        gt_conn.topic, "geometry_msgs/msg/PoseStamped", typestore=out_ts
                    )

            for conn, timestamp, raw in reader.messages(connections=selected):
                counts[conn.topic] = counts.get(conn.topic, 0) + 1
                if first_ts is None:
                    first_ts = timestamp
                last_ts = timestamp

                if conn is lidar_conn:
                    msg = deserialize(raw, conn.msgtype)
                    scan = builder.build(msg)
                    if dry_writer is not None:
                        dry_writer.write(
                            out_conns["scan"],
                            timestamp,
                            out_ts.serialize_cdr(scan, "sensor_msgs/msg/LaserScan"),
                        )
                    continue

                if conn.msgtype not in COPY_TYPES:
                    continue

                if conn.msgtype == "sensor_msgs/msg/CompressedImage":
                    msg = deserialize(raw, conn.msgtype)
                    out_msg = copy_compressed_image(out_ts, msg)
                    if dry_writer is not None:
                        dry_writer.write(
                            out_conns[conn.topic],
                            timestamp,
                            out_ts.serialize_cdr(out_msg, "sensor_msgs/msg/CompressedImage"),
                        )
                elif conn.msgtype == "geometry_msgs/msg/PoseStamped":
                    msg = deserialize(raw, conn.msgtype)
                    out_msg = copy_pose_stamped(out_ts, msg)
                    if dry_writer is not None:
                        dry_writer.write(
                            out_conns[conn.topic],
                            timestamp,
                            out_ts.serialize_cdr(out_msg, "geometry_msgs/msg/PoseStamped"),
                        )
        finally:
            if dry_writer is not None:
                dry_writer.close()

    duration = 0.0 if first_ts is None else (last_ts - first_ts) / 1e9
    print()
    print(f"source          : {args.src}")
    print(f"output          : {'(dry run)' if args.dry_run else args.dst}")
    print(f"duration        : {duration:.1f} s")
    print(f"scan topic      : {args.scan_topic} (frame '{args.scan_frame}', {args.angle_bins} bins)")
    print(
        "height band     : z in ({:.2f}, {:.2f}) m, r in ({:.2f}, {:.2f}) m".format(
            args.zmin, args.zmax, args.rmin, args.rmax
        )
    )
    print(
        "livox           : {} scans, {:.1f}M pts, kept {:.1f}%, {:.0f} valid rays/scan".format(
            builder.scans,
            builder.points_total / 1e6,
            100.0 * builder.points_kept / max(builder.points_total, 1),
            builder.rays_total / max(builder.scans, 1),
        )
    )
    print(
        "livox z range   : [{:.2f}, {:.2f}] m".format(builder.z_min_seen, builder.z_max_seen)
    )
    for topic, count in counts.items():
        print(f"copied          : {topic} ({count} msgs)")
    print(f"elapsed         : {time.time() - started:.1f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
