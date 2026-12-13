"""Full monocular camera + IMU + LiDAR + Cartographer pipeline.

Starts:
  * robot_state_publisher (static sensor tree)
  * orbslam3_ros2_wrapper/mono_imu_node
  * cartographer_node + cartographer_occupancy_grid_node
  * optional RViz2

ORB-SLAM3 needs several seconds to load ORBvoc.txt, so when replaying a bag
start the bag only after the wrapper prints "ORB-SLAM3 Mono-IMU node ready".

Example:
    ros2 launch fusion_bringup fusion_mono_imu.launch.py \
        mode:=5b use_sim_time:=true rviz:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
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


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")

    declared_arguments = [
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
            default_value="false",
            description="Use the /clock topic (rosbag replay, Gazebo, ...).",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Start RViz2.",
        ),
        DeclareLaunchArgument(
            "publish_urdf",
            default_value="true",
            description=(
                "Start robot_state_publisher. Set false when the input bag or "
                "simulator already publishes /tf_static."
            ),
        ),
        DeclareLaunchArgument(
            "vocab_path",
            default_value=PathJoinSubstitution(
                [
                    EnvironmentVariable("HOME"),
                    "cartographer_fusion",
                    "src",
                    "orbslam3_core",
                    "Vocabulary",
                    "ORBvoc.txt",
                ]
            ),
            description="Absolute path to the ORB-SLAM3 vocabulary file.",
        ),
        DeclareLaunchArgument(
            "settings_path",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("fusion_bringup"),
                    "config",
                    "orbslam3",
                    "mono_imu.yaml",
                ]
            ),
            description="Absolute path to the ORB-SLAM3 Mono-IMU settings file.",
        ),
        DeclareLaunchArgument(
            "camera_optical_frame",
            default_value="camera_optical_frame",
            description=(
                "Optical frame used by /visual_constraints. Must match the URDF."
            ),
        ),
        DeclareLaunchArgument(
            "constraint_topic",
            default_value="/visual_constraints",
            description="Topic on which ORB-SLAM3 publishes VisualConstraint.",
        ),
        DeclareLaunchArgument(
            "image_topic",
            default_value="/cam0/image_raw",
            description="Monocular image topic.",
        ),
        DeclareLaunchArgument(
            "imu_topic",
            default_value="/imu0",
            description="IMU topic consumed by ORB-SLAM3 and Cartographer.",
        ),
        DeclareLaunchArgument(
            "enable_viewer",
            default_value="false",
            description="Open the ORB-SLAM3 viewer window.",
        ),
        DeclareLaunchArgument(
            "max_img_queue_size",
            default_value="0",
            description=(
                "Maximum buffered images (0 = unlimited; use 2-5 on a live robot)."
            ),
        ),
        DeclareLaunchArgument(
            "detect_only_loop_closing",
            default_value="true",
            description=(
                "Report loop closures without correcting the internal "
                "ORB-SLAM3 map (Cartographer owns the fused graph)."
            ),
        ),
        DeclareLaunchArgument(
            "cooldown_keyframes",
            default_value="15",
            description=(
                "Minimum keyframe gap between two LOOP_CLOSURE messages."
            ),
        ),
        DeclareLaunchArgument(
            "scan_topic",
            default_value="/scan",
            description="LiDAR scan topic consumed by Cartographer.",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/odom",
            description="Odometry topic consumed by Cartographer (if enabled).",
        ),
        DeclareLaunchArgument(
            "visual_constraint_topic",
            default_value="/visual_constraints",
            description="Visual constraint topic consumed by Cartographer.",
        ),
        DeclareLaunchArgument(
            "occupancy_grid_resolution",
            default_value="0.05",
            description="OccupancyGrid resolution in metres.",
        ),
    ]

    robot_description = _include(
        "common/robot_description.launch.py",
        {
            "use_sim_time": use_sim_time,
            "publish_urdf": LaunchConfiguration("publish_urdf"),
        },
    )

    orbslam3_node = Node(
        package="orbslam3_ros2_wrapper",
        executable="mono_imu_node",
        name="orbslam3_mono_imu_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "vocab_path": ParameterValue(
                    LaunchConfiguration("vocab_path"), value_type=str
                ),
                "settings_path": ParameterValue(
                    LaunchConfiguration("settings_path"), value_type=str
                ),
                "camera_optical_frame": ParameterValue(
                    LaunchConfiguration("camera_optical_frame"), value_type=str
                ),
                "constraint_topic": ParameterValue(
                    LaunchConfiguration("constraint_topic"), value_type=str
                ),
                "image_topic": ParameterValue(
                    LaunchConfiguration("image_topic"), value_type=str
                ),
                "imu_topic": ParameterValue(
                    LaunchConfiguration("imu_topic"), value_type=str
                ),
                "enable_viewer": ParameterValue(
                    LaunchConfiguration("enable_viewer"), value_type=bool
                ),
                "max_img_queue_size": ParameterValue(
                    LaunchConfiguration("max_img_queue_size"), value_type=int
                ),
                "detect_only_loop_closing": ParameterValue(
                    LaunchConfiguration("detect_only_loop_closing"),
                    value_type=bool,
                ),
                "cooldown_keyframes": ParameterValue(
                    LaunchConfiguration("cooldown_keyframes"), value_type=int
                ),
            }
        ],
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

    return LaunchDescription(
        [
            *declared_arguments,
            SetParameter(name="use_sim_time", value=use_sim_time),
            robot_description,
            orbslam3_node,
            cartographer,
        ]
    )
