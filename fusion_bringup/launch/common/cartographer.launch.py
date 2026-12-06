"""Start cartographer_node and cartographer_occupancy_grid_node.

The Lua entrypoint ``cartographer_2d_fusion.lua`` is always the file passed to
``cartographer_node``.  The ``mode`` argument is forwarded to that entrypoint as
the ``FUSION_MODE`` environment variable, and the Lua ``if/else`` chain selects
the matching Layer-2 fragment (core_2d.lua is included exactly once).

Canonical modes:
    lidar_only : LiDAR-only baseline (visual fusion disabled)
    dry_run    : receive visual constraints but with zero weight (logging only)
    sequential : visual sequential constraints, no loop closure
    5a         : sequential + direct 4-way visual loop closure
    5b         : sequential + visual-guided narrow LiDAR loop closure

Backward-compatible aliases such as ``baseline``, ``baseline_lidar_only``,
``dry_run_visual``, ``fusion_5a_direct`` and ``fusion_5b_guided`` are accepted.
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# The single Layer-3 entrypoint.  It includes core_2d.lua and then dispatches on
# the FUSION_MODE environment variable.
_ENTRYPOINT = "cartographer_2d_fusion.lua"

# Requested launch mode -> canonical mode understood by cartographer_2d_fusion.lua.
_MODE_ALIASES = {
    "lidar_only": "lidar_only",
    "baseline": "lidar_only",
    "baseline_lidar_only": "lidar_only",
    "dry_run": "dry_run",
    "dry_run_visual": "dry_run",
    "sequential": "sequential",
    "fusion_sequential": "sequential",
    "5a": "5a",
    "fusion_5a_direct": "5a",
    "loop_5a_direct": "5a",
    "5b": "5b",
    "fusion_5b_guided": "5b",
    "loop_5b_guided": "5b",
}


def _launch_cartographer(context, *args, **kwargs):
    requested_mode = LaunchConfiguration("mode").perform(context).strip().lower()
    if requested_mode not in _MODE_ALIASES:
        raise RuntimeError(
            "Unknown Cartographer mode '{}'. Valid values: {}.".format(
                requested_mode, ", ".join(sorted(_MODE_ALIASES))
            )
        )
    mode = _MODE_ALIASES[requested_mode]

    configuration_directory = LaunchConfiguration(
        "configuration_directory"
    ).perform(context)
    configuration_basename = (
        LaunchConfiguration("configuration_basename").perform(context).strip()
        or _ENTRYPOINT
    )

    configuration_path = os.path.join(
        configuration_directory, configuration_basename
    )
    if not os.path.isfile(configuration_path):
        raise RuntimeError(
            "Cartographer configuration '{}' was not found in '{}'.".format(
                configuration_basename, configuration_directory
            )
        )

    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool
    )

    cartographer_node = Node(
        package="cartographer_ros",
        executable="cartographer_node",
        name="cartographer_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        arguments=[
            "-configuration_directory",
            configuration_directory,
            "-configuration_basename",
            configuration_basename,
        ],
        remappings=[
            # Cartographer's subscribers use relative names by default.
            ("scan", LaunchConfiguration("scan_topic")),
            ("imu", LaunchConfiguration("imu_topic")),
            ("odom", LaunchConfiguration("odom_topic")),
            # The fork subscribes to this absolute topic in node.cpp.
            (
                "/visual_constraints",
                LaunchConfiguration("visual_constraint_topic"),
            ),
        ],
    )

    # Scope FUSION_MODE to the cartographer_node process only.
    cartographer_scope = GroupAction(
        actions=[
            SetEnvironmentVariable("FUSION_MODE", mode),
            cartographer_node,
        ],
    )

    occupancy_grid_node = Node(
        package="cartographer_ros",
        executable="cartographer_occupancy_grid_node",
        name="cartographer_occupancy_grid_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "resolution": ParameterValue(
                    LaunchConfiguration("resolution"), value_type=float
                ),
                "publish_period_sec": ParameterValue(
                    LaunchConfiguration("publish_period_sec"), value_type=float
                ),
            }
        ],
    )

    actions = [
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        cartographer_scope,
        occupancy_grid_node,
    ]

    rviz_enabled = LaunchConfiguration("rviz").perform(context).strip().lower()
    if rviz_enabled in ("1", "true", "yes", "on"):
        rviz_config = LaunchConfiguration("rviz_config").perform(context)
        rviz_arguments = ["-d", rviz_config] if os.path.isfile(rviz_config) else []
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=rviz_arguments,
                parameters=[{"use_sim_time": use_sim_time}],
            )
        )

    return actions


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "mode",
            default_value="5b",
            description=(
                "Cartographer profile: lidar_only (baseline), dry_run, "
                "sequential, 5a or 5b. Legacy aliases (baseline, "
                "fusion_5a_direct, fusion_5b_guided, ...) are also accepted."
            ),
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use the /clock topic (rosbag replay, Gazebo, ...).",
        ),
        DeclareLaunchArgument(
            "configuration_directory",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("fusion_bringup"),
                    "config",
                    "cartographer",
                ]
            ),
            description="Directory containing the Cartographer Lua profiles.",
        ),
        DeclareLaunchArgument(
            "configuration_basename",
            default_value="",
            description=(
                "Optional explicit Lua file name. Empty means use the single "
                "entrypoint cartographer_2d_fusion.lua and select the branch "
                "through the mode argument."
            ),
        ),
        DeclareLaunchArgument(
            "scan_topic",
            default_value="/scan",
            description="LiDAR scan topic remapped to Cartographer's 'scan'.",
        ),
        DeclareLaunchArgument(
            "imu_topic",
            default_value="/imu",
            description="IMU topic remapped to Cartographer's 'imu'.",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/odom",
            description="Odometry topic remapped to Cartographer's 'odom'.",
        ),
        DeclareLaunchArgument(
            "visual_constraint_topic",
            default_value="/visual_constraints",
            description="ORB-SLAM3 visual constraint topic.",
        ),
        DeclareLaunchArgument(
            "resolution",
            default_value="0.05",
            description="OccupancyGrid resolution in metres.",
        ),
        DeclareLaunchArgument(
            "publish_period_sec",
            default_value="1.0",
            description="OccupancyGrid publishing period in seconds.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Start RViz2 together with Cartographer.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("fusion_bringup"),
                    "rviz",
                    "fusion_bringup.rviz",
                ]
            ),
            description=(
                "RViz2 configuration file. If the file does not exist, RViz2 "
                "starts with its built-in default layout."
            ),
        ),
    ]

    return LaunchDescription(
        [*declared_arguments, OpaqueFunction(function=_launch_cartographer)]
    )
