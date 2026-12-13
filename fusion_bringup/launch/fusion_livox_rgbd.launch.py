"""End-to-end replay of the M2DGR-style Livox + RGB-D ground-robot bags.

This launch ties together everything that the raw bag is missing:

  * static TF ``base_link -> camera_optical_frame`` (optical rotation only;
    the translation is a small lever arm and is left at zero),
  * two ``image_transport republish`` nodes that decompress the colour and
    depth topics kept compressed in the prepared bag,
  * the ORB-SLAM3 RGB-D node and Cartographer, via ``fusion_rgbd``,
  * optional ``ros2 bag play`` of the prepared bag after a start delay so
    ORB-SLAM3 has time to load ORBvoc.txt (~10 s).

Run ``prepare_livox_bag.py`` once to produce the prepared bag::

    python3 src/fusion_bringup/scripts/prepare_livox_bag.py \\
        --src ~/Downloads/Corridor01.bag \\
        --dst ~/Datasets/M3DGR/Corridor01_prepared \\
        --zmin -0.4 --zmax 1.5 --rmax 12

Then::

    ros2 launch fusion_bringup fusion_livox_rgbd.launch.py \\
        bag_path:=$HOME/Datasets/M3DGR/Corridor01_prepared mode:=sequential

Use ``bag_path:=""`` to start only the pipeline and play the bag yourself.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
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
    has_bag = IfCondition(
        PythonExpression(["'", LaunchConfiguration("bag_path"), "' != ''"])
    )

    declared_arguments = [
        DeclareLaunchArgument(
            "mode",
            default_value="sequential",
            description="Cartographer profile: lidar_only, dry_run, sequential, 5a, 5b.",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use /clock from the replayed bag.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Start RViz2.",
        ),
        DeclareLaunchArgument(
            "bag_path",
            default_value="",
            description=(
                "Prepared ROS 2 bag to replay. Empty means: do not start a player."
            ),
        ),
        DeclareLaunchArgument(
            "bag_rate",
            default_value="1.0",
            description="Replay rate for the prepared bag.",
        ),
        DeclareLaunchArgument(
            "bag_delay",
            default_value="15.0",
            description=(
                "Seconds to wait before playing the bag, so ORBvoc.txt is loaded."
            ),
        ),
        DeclareLaunchArgument(
            "settings_path",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("fusion_bringup"),
                    "config",
                    "orbslam3",
                    "d435i_rgbd.yaml",
                ]
            ),
            description="ORB-SLAM3 RGB-D settings file.",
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
            "rgb_compressed_topic",
            default_value="/camera/color/image_raw/compressed",
        ),
        DeclareLaunchArgument(
            "depth_compressed_topic",
            default_value="/camera/aligned_depth_to_color/image_raw/compressedDepth",
        ),
        DeclareLaunchArgument(
            "rgb_topic",
            default_value="/camera/color/image_raw",
            description="Decompressed colour topic consumed by ORB-SLAM3.",
        ),
        DeclareLaunchArgument(
            "depth_topic",
            default_value="/camera/aligned_depth_to_color/image_raw",
            description="Decompressed depth topic consumed by ORB-SLAM3.",
        ),
        DeclareLaunchArgument(
            "camera_optical_frame",
            default_value="camera_optical_frame",
        ),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("imu_topic", default_value="/imu"),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        DeclareLaunchArgument(
            "visual_constraint_topic", default_value="/visual_constraints"
        ),
        DeclareLaunchArgument("occupancy_grid_resolution", default_value="0.05"),
        DeclareLaunchArgument(
            "enable_viewer",
            default_value="false",
            description="Open the ORB-SLAM3 Pangolin viewer (needs a display).",
        ),
    ]

    # base_link is the LiDAR / body frame used by the generated /scan.  The
    # camera optical frame only needs the REP-103 -> optical rotation; the
    # camera-to-LiDAR translation is unknown for these bags and, at ~0.1 m,
    # contributes millimetres to the SE(2) visual factor.
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_optical_tf",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "0.0",
            "--roll", "-1.5707963", "--pitch", "0.0", "--yaw", "-1.5707963",
            "--frame-id", "base_link",
            "--child-frame-id", LaunchConfiguration("camera_optical_frame"),
        ],
        output="screen",
    )

    republish_rgb = Node(
        package="image_transport",
        executable="republish",
        name="republish_rgb",
        arguments=["compressed", "raw"],
        remappings=[
            ("in/compressed", LaunchConfiguration("rgb_compressed_topic")),
            ("out", LaunchConfiguration("rgb_topic")),
        ],
        output="screen",
    )

    republish_depth = Node(
        package="image_transport",
        executable="republish",
        name="republish_depth",
        arguments=["compressedDepth", "raw"],
        remappings=[
            ("in/compressedDepth", LaunchConfiguration("depth_compressed_topic")),
            ("out", LaunchConfiguration("depth_topic")),
        ],
        output="screen",
    )

    pipeline = _include(
        "fusion_rgbd.launch.py",
        {
            "mode": LaunchConfiguration("mode"),
            "use_sim_time": use_sim_time,
            "rviz": LaunchConfiguration("rviz"),
            "publish_urdf": "false",
            "vocab_path": LaunchConfiguration("vocab_path"),
            "settings_path": LaunchConfiguration("settings_path"),
            "camera_optical_frame": LaunchConfiguration("camera_optical_frame"),
            "rgb_topic": LaunchConfiguration("rgb_topic"),
            "depth_topic": LaunchConfiguration("depth_topic"),
            "scan_topic": LaunchConfiguration("scan_topic"),
            "imu_topic": LaunchConfiguration("imu_topic"),
            "odom_topic": LaunchConfiguration("odom_topic"),
            "visual_constraint_topic": LaunchConfiguration(
                "visual_constraint_topic"
            ),
            "occupancy_grid_resolution": LaunchConfiguration(
                "occupancy_grid_resolution"
            ),
            "enable_viewer": LaunchConfiguration("enable_viewer"),
        },
    )

    play_bag = TimerAction(
        period=LaunchConfiguration("bag_delay"),
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "bag", "play",
                    LaunchConfiguration("bag_path"),
                    "--clock",
                    "--rate", LaunchConfiguration("bag_rate"),
                ],
                output="screen",
                condition=has_bag,
                on_exit=Shutdown(),
            )
        ],
    )

    return LaunchDescription(
        [
            *declared_arguments,
            SetParameter(name="use_sim_time", value=use_sim_time),
            static_tf,
            republish_rgb,
            republish_depth,
            pipeline,
            play_bag,
        ]
    )
