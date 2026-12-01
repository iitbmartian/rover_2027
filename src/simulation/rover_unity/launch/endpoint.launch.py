"""The ROS-TCP endpoint Unity connects to.

ros2 launch rover_unity endpoint.launch.py ros_ip:=127.0.0.1 port:=10000
"""

import socket

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    ip = LaunchConfiguration("ros_ip").perform(context)
    port = int(LaunchConfiguration("port").perform(context))
    with socket.socket() as probe:
        if probe.connect_ex((ip, port)) == 0:
            # a leftover endpoint, maybe on another ROS_DOMAIN_ID, would take Unity's connection
            raise RuntimeError(f"{ip}:{port} is taken, stop the other endpoint first")
    return [
        Node(
            package="rover_unity",
            executable="unity_endpoint.py",
            name="unity_endpoint",
            output="screen",
            parameters=[{"ROS_IP": ip, "ROS_TCP_PORT": port}],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("ros_ip", default_value="127.0.0.1", description="bind address"),
            DeclareLaunchArgument("port", default_value="10000", description="TCP port of Unity"),
            OpaqueFunction(function=setup),
        ]
    )
