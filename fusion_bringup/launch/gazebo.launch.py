"""Spawn the fusion sensor rig in Gazebo Sim (Ignition) for visualization.

This launch file starts:
  * Gazebo Sim with an empty world,
  * robot_state_publisher (the URDF/xacro static sensor tree),
  * a /clock bridge so ROS nodes can use simulated time,
  * ros_gz_sim create to insert the robot model.

The URDF contains visual, collision and inertial data, so the model is a real
physics body in Gazebo (not just an RViz marker).  No simulated sensor plugin
is attached yet: Gazebo only displays the geometry.  Cartographer still needs
real /scan and /visual_constraints, or Gazebo sensor plugins added later.

Examples:
    # GUI, empty world
    ros2 launch fusion_bringup gazebo.launch.py

    # Headless (server only), e.g. over SSH
    ros2 launch fusion_bringup gazebo.launch.py gz_args:="-s -r empty.sdf"

    # Different spawn pose
    ros2 launch fusion_bringup gazebo.launch.py x:=1.0 y:=-0.5 z:=0.2
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
            "gz_args",
            default_value="empty.sdf -r",
            description=(
                "Arguments passed to `ign gazebo`/`gz sim`. Add -s for "
                "headless (server only)."
            ),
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
            default_value="0.1",
            description="Spawn height in metres (body bottom rests at z=0).",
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

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"],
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
            clock_bridge,
            robot_description,
            spawn,
        ]
    )
