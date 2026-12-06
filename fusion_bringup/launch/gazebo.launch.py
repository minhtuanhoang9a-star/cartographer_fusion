"""Spawn the fusion sensor rig in Gazebo Sim (Ignition Fortress).

This launch file starts:
  * Gazebo Sim with the bundled ``worlds/fusion_sim.sdf`` world,
  * robot_state_publisher (the URDF/xacro sensor tree),
  * one ros_gz_bridge using ``config/gazebo_bridge.yaml`` (clock, /scan,
    /imu, camera image + camera_info, /cmd_vel, /odom, /joint_states),
  * ros_gz_sim create to insert the robot model.

The URDF contains visual, collision, inertial data and Gazebo sensor tags, so
the robot is a real physics body and publishes simulated sensor data.

Examples:
    # GUI, bundled sensor world
    ros2 launch fusion_bringup gazebo.launch.py

    # Headless (server only), e.g. over SSH
    ros2 launch fusion_bringup gazebo.launch.py gz_args:="-s -r"

    # Different spawn pose
    ros2 launch fusion_bringup gazebo.launch.py x:=1.0 y:=-0.5 z:=0.2

    # Do not start the ROS <-> Gazebo bridge (Gazebo only)
    ros2 launch fusion_bringup gazebo.launch.py bridge:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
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


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_name = LaunchConfiguration("robot_name")
    world = LaunchConfiguration("world")
    bridge = LaunchConfiguration("bridge")

    declared_arguments = [
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use the Gazebo /clock topic.",
        ),
        DeclareLaunchArgument(
            "publish_urdf",
            default_value="true",
            description="Start robot_state_publisher for the sensor tree.",
        ),
        DeclareLaunchArgument(
            "legacy_frame_aliases",
            default_value="true",
            description="Also publish the legacy `lidar` and `imu` frames.",
        ),
        DeclareLaunchArgument(
            "world",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("fusion_bringup"),
                    "worlds",
                    "fusion_sim.sdf",
                ]
            ),
            description="Absolute path to the Gazebo world file.",
        ),
        DeclareLaunchArgument(
            "gz_args",
            default_value=[world, " -r"],
            description=(
                "Arguments passed to `ign gazebo`/`gz sim`. Add -s for "
                "headless (server only)."
            ),
        ),
        DeclareLaunchArgument(
            "bridge",
            default_value="true",
            description="Start the ros_gz_bridge with config/gazebo_bridge.yaml.",
        ),
        DeclareLaunchArgument(
            "bridge_config",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("fusion_bringup"),
                    "config",
                    "gazebo_bridge.yaml",
                ]
            ),
            description="ros_gz_bridge YAML configuration file.",
        ),
        DeclareLaunchArgument(
            "robot_name",
            default_value="fusion_robot",
            description="Entity name inside the Gazebo world.",
        ),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument(
            "z",
            default_value="0.02",
            description=(
                "Spawn height of base_link in metres.  At rest base_link is "
                "on the ground plane (wheels touch at z=0)."
            ),
        ),
    ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={
            "gz_args": LaunchConfiguration("gz_args"),
            "on_exit_shutdown": "true",
        }.items(),
    )

    robot_description = _include(
        "common/robot_description.launch.py",
        {
            "use_sim_time": use_sim_time,
            "publish_urdf": LaunchConfiguration("publish_urdf"),
            "legacy_frame_aliases": LaunchConfiguration("legacy_frame_aliases"),
        },
    )

    sim_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_bridge",
        output="screen",
        parameters=[{"config_file": LaunchConfiguration("bridge_config")}],
        condition=IfCondition(bridge),
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_fusion_robot",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            robot_name,
            "-x",
            LaunchConfiguration("x"),
            "-y",
            LaunchConfiguration("y"),
            "-z",
            LaunchConfiguration("z"),
        ],
    )

    return LaunchDescription(
        [
            *declared_arguments,
            SetParameter(name="use_sim_time", value=use_sim_time),
            gazebo,
            sim_bridge,
            robot_description,
            spawn,
        ]
    )
