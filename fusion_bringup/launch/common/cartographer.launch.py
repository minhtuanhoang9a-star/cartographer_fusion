"""Start cartographer_node and cartographer_occupancy_grid_node.

The ``mode`` argument selects which Lua profile is loaded.  All profiles are
expected to live in the same directory as ``base_2d.lua`` so that Cartographer's
``include "base_2d.lua"`` always resolves inside this package.

Supported modes:
    baseline : baseline_lidar_only.lua (fallback: baseline_2d.lua)
    dry_run  : dry_run_visual.lua
    5a       : fusion_5a_direct.lua
    5b       : fusion_5b_guided.lua

The aliases ``baseline_lidar_only``, ``dry_run_visual``, ``fusion_5a_direct``
and ``fusion_5b_guided`` are accepted as well.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Mode -> ordered list of candidate Lua files.  The first existing file wins;
# this keeps compatibility with the older baseline_2d.lua name.
_MODE_CANDIDATES = {
    "baseline": ("baseline_lidar_only.lua", "baseline_2d.lua"),
    "baseline_lidar_only": ("baseline_lidar_only.lua", "baseline_2d.lua"),
    "dry_run": ("dry_run_visual.lua",),
    "dry_run_visual": ("dry_run_visual.lua",),
    "5a": ("fusion_5a_direct.lua",),
    "fusion_5a_direct": ("fusion_5a_direct.lua",),
    "5b": ("fusion_5b_guided.lua",),
    "fusion_5b_guided": ("fusion_5b_guided.lua",),
}


def _launch_cartographer(context, *args, **kwargs):
    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    if mode not in _MODE_CANDIDATES:
        raise RuntimeError(
            "Unknown Cartographer mode '{}'. Valid values: {}.".format(
                mode, ", ".join(sorted(_MODE_CANDIDATES))
            )
        )

    configuration_directory = LaunchConfiguration(
        "configuration_directory"
    ).perform(context)
    configuration_basename = LaunchConfiguration(
        "configuration_basename"
    ).perform(context).strip()

    if not configuration_basename:
        candidates = _MODE_CANDIDATES[mode]
        configuration_basename = next(
            (
                candidate
                for candidate in candidates
                if os.path.isfile(
                    os.path.join(configuration_directory, candidate)
                )
            ),
            candidates[0],
        )
        if not os.path.isfile(
            os.path.join(configuration_directory, configuration_basename)
        ):
            raise RuntimeError(
                "Cartographer profile '{}' for mode '{}' was not found in '{}'. "
                "Available candidates: {}.".format(
                    configuration_basename,
                    mode,
                    configuration_directory,
                    ", ".join(candidates),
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
        cartographer_node,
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
                "Cartographer profile: baseline, dry_run, 5a or 5b "
                "(long Lua names are also accepted)."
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
                "Optional explicit Lua file name. Empty means: select it from "
                "the requested mode."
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
