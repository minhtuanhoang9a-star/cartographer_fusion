"""Publish the static sensor tree (URDF/xacro) through robot_state_publisher.

This launch file is the only place where /tf_static for the sensor rig is
created.  Set ``publish_urdf:=false`` when an input bag or a simulator already
provides the same static transforms (otherwise TF frames are published twice).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    publish_urdf = LaunchConfiguration("publish_urdf")
    robot_description_file = LaunchConfiguration("robot_description_file")
    legacy_frame_aliases = LaunchConfiguration("legacy_frame_aliases")

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                robot_description_file,
                " ",
                "legacy_frame_aliases:=",
                legacy_frame_aliases,
            ]
        ),
        value_type=str,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the /clock topic (rosbag replay, Gazebo, ...).",
            ),
            DeclareLaunchArgument(
                "publish_urdf",
                default_value="true",
                description=(
                    "Start robot_state_publisher. Set false when the bag or "
                    "simulator already publishes the same /tf_static frames."
                ),
            ),
            DeclareLaunchArgument(
                "robot_description_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("fusion_bringup"),
                        "urdf",
                        "robot_sensors.urdf.xacro",
                    ]
                ),
                description="Absolute path to the robot xacro/URDF file.",
            ),
            DeclareLaunchArgument(
                "legacy_frame_aliases",
                default_value="true",
                description=(
                    "Also publish the legacy `lidar` and `imu` frame aliases."
                ),
            ),
            SetParameter(name="use_sim_time", value=use_sim_time),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    }
                ],
                condition=IfCondition(publish_urdf),
            ),
        ]
    )
