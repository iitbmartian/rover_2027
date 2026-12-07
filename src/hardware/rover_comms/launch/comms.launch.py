"""The link nodes of one computer: those config/site.yaml lists for host:=.

host and site default to ROVER_HOST and ROVER_SITE, which install_comms.sh writes into
/etc/rover/ros.env. The bridge runs as the rover-bridge service, not from here.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from rover_comms import site_config


def start(context, *_):
    share = Path(get_package_share_directory("rover_comms"))
    host = LaunchConfiguration("host").perform(context)
    if not host:
        raise RuntimeError("give host:=<name in site.yaml>, or source /etc/rover/ros.env")
    site = site_config.load(
        LaunchConfiguration("site").perform(context) or share / "config" / "site.yaml"
    )
    params = LaunchConfiguration("params").perform(context) or str(share / "config" / "comms.yaml")
    wanted = site_config.nodes(site, host)  # raises for a host that is not in the file
    extra = {"bridge_supervisor": [{"peer_address": site_config.supervisor_peer(site)}]}
    started = [
        Node(
            package="rover_comms",
            executable=name,
            name=name,
            parameters=[params, *extra.get(name, [])],
            output="screen",
        )
        for name in wanted
    ]
    return [LogInfo(msg=f"rover_comms on {host}: {', '.join(wanted) or 'no link nodes'}"), *started]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "host",
                default_value=EnvironmentVariable("ROVER_HOST", default_value=""),
                description="this computer's name in site.yaml",
            ),
            DeclareLaunchArgument(
                "site",
                default_value=EnvironmentVariable("ROVER_SITE", default_value=""),
                description="the site file; empty: config/site.yaml of the package",
            ),
            DeclareLaunchArgument(
                "params",
                default_value="",
                description="a parameter file instead of config/comms.yaml",
            ),
            OpaqueFunction(function=start),
        ]
    )
