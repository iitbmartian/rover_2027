"""Start the nodes that report the health of the power box and of this computer.

ros2 launch rover_health health.launch.py                                  # the Pi: all four nodes
ros2 launch rover_health health.launch.py nodes:=power_box_bridge
ros2 launch rover_health health.launch.py computer:=jetson                 # its monitor only

nodes      the nodes to start, separated by commas: power_box_bridge, computer_monitor,
           power_health, computer_health. Empty (the default): all four on the
           Pi, computer_monitor alone on another computer
computer   which computer of configs/health/computers.yaml this one is: pi, jetson or nuc (pi)

The Pi runs every node: the power box bridge (the ESP32 reaches the Pi by Wi-Fi), the two verdicts,
and a monitor of its own. Every other computer runs only its computer_monitor, with
its own `computer`; asking it for another node is an error. A monitor is named after its computer,
computer_monitor_<computer>, so that they share one ROS domain. The arguments params, late_params,
names and use_sim_time are those of NodeSettings in rover_node_kit.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_health.node_choice import NodeChoice
from rover_health.settings import PACKAGE, PackageFiles
from rover_node_kit.launch.node_settings import NodeSettings

DEFAULT_COMPUTER_TOPIC = "health/computers/pi"  # the name in config/names.yaml


class HealthLaunch:
    """The launch description of the health nodes."""

    def description(self):
        """The nodes and computer arguments, the four NodeSettings arguments, then the nodes."""
        arguments = [
            DeclareLaunchArgument(
                "nodes",
                default_value="",
                description="nodes; empty: all on the Pi, the monitor elsewhere",
            ),
            DeclareLaunchArgument("computer", default_value="pi", description="this computer"),
        ]
        return LaunchDescription(
            [*arguments, *NodeSettings.arguments(), OpaqueFunction(function=self._start)]
        )

    @staticmethod
    def _start(context):
        settings = NodeSettings.read(context)
        computer = LaunchConfiguration("computer").perform(context)
        choice = NodeChoice(computer)
        wanted = choice.nodes(LaunchConfiguration("nodes").perform(context))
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
                    name=choice.graph_name(name),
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
