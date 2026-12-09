"""Start the e-stop node, the one owner of safety/estop, with its settings from config/estop.yaml.

ros2 launch rover_safety safety.launch.py
ros2 launch rover_safety safety.launch.py params:=/path/one.yaml,/path/two.yaml

It starts released (start_stopped false), and is started again one second after it dies. The nodes
that follow count the silence as a stop. The new node starts released, so a stop that was on
before the death is gone. It runs on wall time
unless use_sim_time:=true, though the hold-off is a person's timing. rover_description's
rover_limits.yaml comes first, as for every other node of the drive stack. The arguments params,
late_params, names and use_sim_time are those of NodeSettings in rover_node_kit.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from rover_node_kit.launch.node_settings import NodeSettings

RESPAWN_DELAY = 1.0  # s


class SafetyLaunch:
    """The launch description of the e-stop node."""

    def description(self):
        """The four NodeSettings arguments, then the node."""
        return LaunchDescription([*NodeSettings.arguments(), OpaqueFunction(function=self._start)])

    @staticmethod
    def _start(context):
        settings = NodeSettings.read(context)
        limits = Path(get_package_share_directory("rover_description")) / "config"
        own = Path(get_package_share_directory("rover_safety")) / "config" / "estop.yaml"
        return [
            Node(
                package="rover_safety",
                executable="estop",
                name="estop",
                output="screen",
                parameters=settings.parameters([str(limits / "rover_limits.yaml"), str(own)]),
                remappings=list(settings.renames),
                respawn=True,
                respawn_delay=RESPAWN_DELAY,
            )
        ]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return SafetyLaunch().description()
