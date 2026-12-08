"""Run the joystick driver: ros2 launch rover_joy joy.launch.py"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("rover_joy"), "config")
    with open(os.path.join(config, "names.yaml")) as f:
        names = yaml.safe_load(f)["names"]
    return LaunchDescription(
        [
            Node(
                package="joy",
                executable="joy_node",
                name="joy_node",
                output="screen",
                parameters=[os.path.join(config, "joy.yaml")],
                remappings=[(old, new) for old, new in names.items() if old != new],
            )
        ]
    )
