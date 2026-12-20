"""Start biobox_driver: values from configs/bio/nodes/biobox_driver.yaml, names from
configs/bio/names.yaml.

ros2 launch rover_biobox biobox.launch.py

No box is connected at start: box_supervisor of rover_bio_control calls connect_box. Its launch file
is bio_control.launch.py. A launch file that composes the stack sets the arguments params,
late_params, names and use_sim_time of NodeSettings in rover_node_kit. The node's own file loads
first, then those arguments; a names:= file may rename topics.
"""

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from rover_biobox.settings import NODE, PACKAGE, PackageFiles
from rover_node_kit.launch.node_settings import NodeSettings


class BioboxLaunch:
    """The launch description of the biobox driver."""

    def __init__(self, files):
        self._files = files

    def description(self):
        """The four NodeSettings arguments, then the driver."""
        return LaunchDescription([*NodeSettings.arguments(), OpaqueFunction(function=self._start)])

    def _start(self, context):
        settings = NodeSettings.read(context)
        renames = list(settings.renames)
        return [
            Node(
                package=PACKAGE,
                executable=NODE,
                name=NODE,
                output="screen",
                parameters=settings.parameters(self._files.parameters()),
                remappings=self._files.remappings(renames) + renames,
            )
        ]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return BioboxLaunch(PackageFiles()).description()
