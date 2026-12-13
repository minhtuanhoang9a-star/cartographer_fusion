#!/usr/bin/env bash
# One-shot replay of an M2DGR-style Livox + RealSense RGB-D bag through the
# Cartographer / ORB-SLAM3 fusion pipeline.
#
#   ./replay_corridor01.sh [mode] [source-bag]
#
# mode        Cartographer profile: lidar_only | dry_run | sequential | 5a | 5b
#             (default: sequential)
# source-bag  ROS 1 .bag file or ROS 2 bag directory
#             (default: ~/Downloads/Corridor01.bag)
#
# The first invocation converts the source into a prepared ROS 2 bag under
# ~/Datasets/M3DGR/<name>_prepared (only /scan + compressed colour/depth).
# Later invocations reuse that prepared bag.
#
# Environment overrides:
#   PREPARED_DIR   where the prepared bag is written
#   ROS_DOMAIN_ID  forwarded to ROS 2 (default: unchanged)
#   RVIS           set to true to start RViz2
set +u

MODE="${1:-sequential}"
SRC="${2:-$HOME/Downloads/Corridor01.bag}"
NAME="$(basename "$SRC")"
NAME="${NAME%.bag}"
NAME="${NAME%_humble}"
PREPARED="${PREPARED_DIR:-$HOME/Datasets/M3DGR/${NAME}_prepared}"

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
WS="$(cd "$SCRIPT_DIR/../../.." && pwd)"

if [ ! -d "$PREPARED" ]; then
  echo "[replay] prepared bag missing, converting $SRC ..."
  python3 "$SCRIPT_DIR/prepare_livox_bag.py" \
      --src "$SRC" --dst "$PREPARED" \
      --zmin -0.4 --zmax 1.5 --rmax 12 || exit 1
fi

unset LD_LIBRARY_PATH
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

exec ros2 launch fusion_bringup fusion_livox_rgbd.launch.py \
    bag_path:="$PREPARED" \
    mode:="$MODE" \
    rviz:="${RVIZ:-false}"
