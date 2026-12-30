"""Fast replay path: Cartographer only, fed by a prepared ROS 2 bag.

The bag is expected to contain the LiDAR scan, /tf, /tf_static and, when
benchmarking the visual profiles, /visual_constraints recorded by a previous
ORB-SLAM3 run.  ORB-SLAM3 is intentionally not started here, so Ceres/Lua tuning
does not pay the ORBvoc.txt loading cost.

By default robot_state_publisher is disabled because the bag already contains
/tf_static.  Set publish_urdf:=true only for bags without static transforms.

Example:
    ros2 launch fusion_bringup replay_cartographer_only.launch.py \
        bag_path:=/data/room.bag mode:=5b bag_rate:=0.5 rviz:=false
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def _include(launch_file, launch_arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("fusion_bringup"), "launch", launch_file]
            )
        ),
        launch_arguments=launch_arguments.items(),
    )


def _launch_gt_path_publisher(context, *args, **kwargs):
    gt_tum = LaunchConfiguration("gt_tum").perform(context).strip()
    if not gt_tum:
        return []
    gt_ref_tum = LaunchConfiguration("gt_ref_tum").perform(context).strip()
    if not gt_ref_tum:
        raise RuntimeError(
            "gt_ref_tum must be set when gt_tum is set. It is the reference "
            "SLAM TUM trajectory used to align gt_map to Cartographer's map."
        )
    return [
        Node(
            package="fusion_bringup",
            executable="publish_gt_path.py",
            name="gt_path_publisher",
            output="screen",
            arguments=[
                "--gt-tum",
                gt_tum,
                "--ref-tum",
                gt_ref_tum,
                "--path-topic",
                LaunchConfiguration("gt_path_topic").perform(context),
                "--frame-id",
                "map",
            ],
        )
    ]


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")

    declared_arguments = [
        DeclareLaunchArgument(
            "bag_path",
            description="Absolute path to the prepared ROS 2 bag to replay.",
        ),
        DeclareLaunchArgument(
            "mode",
            default_value="5b",
            description=(
                "Cartographer profile: lidar_only (baseline), dry_run, "
                "sequential, 5a or 5b."
            ),
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use the bag /clock topic.",
        ),
        DeclareLaunchArgument(
            "bag_rate",
            default_value="1.0",
            description=(
                "Bag playback rate. Use 0.5 for benchmark runs so no scan or "
                "constraint is dropped."
            ),
        ),
        DeclareLaunchArgument(
            "bag_start_delay",
            default_value="1.0",
            description="Seconds to wait before starting ros2 bag play.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Start RViz2.",
        ),
        DeclareLaunchArgument(
            "publish_urdf",
            default_value="false",
            description=(
                "Start robot_state_publisher. Keep false when the bag already "
                "contains /tf_static to avoid double static TF."
            ),
        ),
        DeclareLaunchArgument(
            "scan_topic",
            default_value="/scan",
            description="LiDAR scan topic inside the bag.",
        ),
        DeclareLaunchArgument(
            "imu_topic",
            default_value="/imu",
            description="IMU topic inside the bag (if Cartographer uses it).",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/odom",
            description="Odometry topic inside the bag (if Cartographer uses it).",
        ),
        DeclareLaunchArgument(
            "visual_constraint_topic",
            default_value="/visual_constraints",
            description="Visual constraint topic inside the bag.",
        ),
        DeclareLaunchArgument(
            "occupancy_grid_resolution",
            default_value="0.05",
            description="OccupancyGrid resolution in metres.",
        ),
        DeclareLaunchArgument(
            "gt_tum",
            default_value="",
            description=(
                "Optional ground-truth TUM file to publish as /gt_path in the "
                "map frame, synchronized to bag /clock. Empty disables it."
            ),
        ),
        DeclareLaunchArgument(
            "gt_ref_tum",
            default_value="",
            description=(
                "Reference SLAM TUM file in the Cartographer map frame, used "
                "to align gt_tum. Required when gt_tum is set."
            ),
        ),
        DeclareLaunchArgument(
            "gt_path_topic",
            default_value="/gt_path",
            description="Topic used for the aligned ground-truth Path.",
        ),
    ]

    robot_description = _include(
        "common/robot_description.launch.py",
        {
            "use_sim_time": use_sim_time,
            "publish_urdf": LaunchConfiguration("publish_urdf"),
        },
    )

    cartographer = _include(
        "common/cartographer.launch.py",
        {
            "mode": LaunchConfiguration("mode"),
            "use_sim_time": use_sim_time,
            "rviz": LaunchConfiguration("rviz"),
            "scan_topic": LaunchConfiguration("scan_topic"),
            "imu_topic": LaunchConfiguration("imu_topic"),
            "odom_topic": LaunchConfiguration("odom_topic"),
            "visual_constraint_topic": LaunchConfiguration(
                "visual_constraint_topic"
            ),
            "resolution": LaunchConfiguration("occupancy_grid_resolution"),
        },
    )

    bag_play = ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "play",
            LaunchConfiguration("bag_path"),
            "--clock",
            "--rate",
            LaunchConfiguration("bag_rate"),
        ],
        name="rosbag_play",
        output="screen",
    )

    return LaunchDescription(
        [
            *declared_arguments,
            SetParameter(name="use_sim_time", value=use_sim_time),
            robot_description,
            cartographer,
            OpaqueFunction(function=_launch_gt_path_publisher),
            TimerAction(
                period=LaunchConfiguration("bag_start_delay"),
                actions=[bag_play],
            ),
        ]
    )
