"""The link nodes of one machine.

side:=base starts the heartbeat, side:=rover the watchdog and the bridge supervisor.

The bridge itself runs as the rover-bridge service (scripts/install_comms.sh), not from here.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = {"base": ["link_heartbeat"], "rover": ["link_watchdog", "bridge_supervisor"]}


def start(context, *_):
    side = LaunchConfiguration("side").perform(context)
    if side not in NODES:
        raise RuntimeError("side must be rover or base")
    params = LaunchConfiguration("params").perform(context)
    params = params or str(
        Path(get_package_share_directory("rover_comms")) / "config" / "comms.yaml"
    )
    return [
        Node(
            package="rover_comms", executable=name, name=name, parameters=[params], output="screen"
        )
        for name in NODES[side]
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("side", description="rover or base"),
            DeclareLaunchArgument(
                "params",
                default_value="",
                description="a parameter file instead of config/comms.yaml",
            ),
            OpaqueFunction(function=start),
        ]
    )
