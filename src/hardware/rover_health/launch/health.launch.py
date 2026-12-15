"""Start the nodes that report the health of the power box and of this computer.

ros2 launch rover_health health.launch.py
ros2 launch rover_health health.launch.py nodes:=power_box_bridge
ros2 launch rover_health health.launch.py nodes:=computer_monitor computer:=jetson

nodes      the nodes to start, separated by commas: power_box_bridge, computer_monitor,
           power_health, computer_health, health_summary (all five)
computer   which computer of configs/health/computers.yaml this one is: pi, jetson or nuc (pi)

The power box bridge runs on the Pi, which the ESP32 reaches by Wi-Fi. A computer monitor runs on
each computer that is to be watched, with its own `computer`. The arguments params, late_params,
names and use_sim_time are those of NodeSettings in rover_node_kit.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_health.settings import PACKAGE, PackageFiles
from rover_node_kit.launch.node_settings import NodeSettings

NODES = (
    "power_box_bridge",
    "computer_monitor",
    "power_health",
    "computer_health",
    "health_summary",
)
DEFAULT_COMPUTER_TOPIC = "health/computers/pi"  # the name in config/names.yaml


class HealthLaunch:
    """The launch description of the health nodes."""

    def description(self):
        """The nodes and computer arguments, the four NodeSettings arguments, then the nodes."""
        arguments = [
            DeclareLaunchArgument("nodes", default_value=",".join(NODES), description="nodes"),
            DeclareLaunchArgument("computer", default_value="pi", description="this computer"),
        ]
        return LaunchDescription(
            [*arguments, *NodeSettings.arguments(), OpaqueFunction(function=self._start)]
        )

    @staticmethod
    def _start(context):
        settings = NodeSettings.read(context)
        wanted = NodeSettings.split(LaunchConfiguration("nodes").perform(context))
        unknown = [name for name in wanted if name not in NODES]
        if unknown:
            raise RuntimeError(f"unknown nodes {unknown}: the nodes are {list(NODES)}")
        computer = LaunchConfiguration("computer").perform(context)
        files = PackageFiles()
        started = []
        for name in wanted:
            own = files.parameters(name)
            renames = list(settings.renames)
            if name == "computer_monitor":
                own.append({"computer": computer})
                renames.append((DEFAULT_COMPUTER_TOPIC, f"health/computers/{computer}"))
            started.append(
                Node(
                    package=PACKAGE,
                    executable=name,
                    name=name,
                    output="screen",
                    parameters=settings.parameters(own),
                    remappings=files.remappings(name, renames),
                    respawn=True,
                    respawn_delay=2.0,
                )
            )
        return started


def generate_launch_description():
    """Entry point of ros2 launch."""
    return HealthLaunch().description()
