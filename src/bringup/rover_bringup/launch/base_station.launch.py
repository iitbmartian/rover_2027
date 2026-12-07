"""What the operator dashboard needs on the base station: foxglove_bridge and teleop_keys.

ros2 launch rover_bringup base_station.launch.py
ros2 launch rover_bringup base_station.launch.py sim_camera:=/camera/image_raw    # with Gazebo

The bridge listens on this machine only; address:=0.0.0.0 lets a second laptop connect.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RESPAWN_DELAY = 1.0  # s


def share(package, *parts):
    return os.path.join(get_package_share_directory(package), *parts)


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    settings = share("rover_bringup", "config", "base_station.yaml")
    teleop = [
        share("rover_description", "config", "rover_limits.yaml"),
        share("rover_mobility", "config", "teleop.yaml"),
    ]
    again = {"output": "screen", "respawn": True, "respawn_delay": RESPAWN_DELAY}
    nodes = [
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            parameters=[settings, {"address": value("address"), "port": int(value("port"))}],
            **again,
        ),
        Node(
            package="rover_mobility",
            executable="teleop_keys",
            name="teleop_keys",
            parameters=teleop,
            **again,
        ),
    ]
    camera = value("sim_camera")
    if camera:
        nodes.append(
            Node(
                package="image_transport",
                executable="republish",
                name="camera_jpeg",
                parameters=[settings],
                remappings=[("in", camera), ("out/compressed", camera + "/compressed")],
                **again,
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("address", default_value="127.0.0.1", description="bind address"),
            DeclareLaunchArgument("port", default_value="8765", description="of the WebSocket"),
            DeclareLaunchArgument(
                "sim_camera", default_value="", description="raw image topic to send as JPEG"
            ),
            OpaqueFunction(function=setup),
        ]
    )
