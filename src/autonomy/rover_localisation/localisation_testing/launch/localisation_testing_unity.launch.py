"""The window of the localisation tests, running them in Unity instead of Gazebo.

    ros2 launch localisation_testing localisation_testing_unity.launch.py
    ros2 launch localisation_testing localisation_testing_unity.launch.py ros_ip:=192.168.1.20

The same cases, sensor setups and report as localisation_testing.launch.py. Each run starts the
drive stack and the endpoint Unity connects to, and waits for Unity: open the project, press Play
when the status says "waiting for Unity". The scene has to publish /odom (the truth), /imu/data and
/gps/fix with the ROS time, see the README. The tests run in a ROS domain of their own
(test_domain), kept to this machine, because they drive a rover.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def window(context):
    arguments = ["--simulator", "unity"]
    arguments += ["--domain", LaunchConfiguration("test_domain").perform(context)]
    out = LaunchConfiguration("output_dir").perform(context)
    if out:
        arguments += ["--out", out]
    return [
        Node(
            package="localisation_testing",
            executable="localisation_gui.py",
            arguments=arguments,
            # the address the endpoint listens on, as ROS Settings of the Unity project has it
            additional_env={"UNITY_ROS_IP": LaunchConfiguration("ros_ip").perform(context)},
            output="screen",
            # a cancelled run takes a while to stop what it started, which must not be cut short
            sigterm_timeout="120",
            sigkill_timeout="30",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output_dir",
                default_value="",
                description="results folder, a new one in ~/localisation_results when empty",
            ),
            DeclareLaunchArgument(
                "test_domain", default_value="73", description="ROS_DOMAIN_ID of the test runs"
            ),
            DeclareLaunchArgument(
                "ros_ip", default_value="127.0.0.1", description="address of the endpoint for Unity"
            ),
            OpaqueFunction(function=window),
        ]
    )
