"""Start the biobox nodes: values from configs/bio/nodes/<node>.yaml, names from
configs/bio/names.yaml.

ros2 launch rover_biobox biobox.launch.py
ros2 launch rover_biobox biobox.launch.py nodes:=biobox_driver,box_supervisor

No box is connected at start: send a SelectBox goal on biobox/select_box. The panorama needs a
camera on panorama_camera, whose driver does not exist yet. A launch file that composes the stack
sets the arguments params, late_params, names and use_sim_time of NodeSettings in rover_node_kit.
A node's own file loads first, then those arguments; a names:= file may rename topics.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_biobox.settings import NODES, PACKAGE, PackageFiles
from rover_node_kit.launch.node_settings import NodeSettings


class BioboxLaunch:
    """The launch description of the biobox nodes."""

    DEFAULT = ",".join(NODES)

    def __init__(self, files):
        self._files = files

    def description(self):
        """Argument nodes, the four NodeSettings ones, then the nodes."""
        nodes = DeclareLaunchArgument(
            "nodes", default_value=self.DEFAULT, description="biobox nodes to start, commas"
        )
        return LaunchDescription(
            [nodes, *NodeSettings.arguments(), OpaqueFunction(function=self._start)]
        )

    def _start(self, context):
        settings = NodeSettings.read(context)
        names = NodeSettings.split(LaunchConfiguration("nodes").perform(context))
        unknown = set(names) - set(NODES)
        if unknown:
            raise RuntimeError(f"not a biobox node: {', '.join(sorted(unknown))}")
        renames = list(settings.renames)
        return [self._node(name, settings, renames) for name in dict.fromkeys(names)]

    def _node(self, name, settings, renames):
        return Node(
            package=PACKAGE,
            executable=name,
            name=name,
            output="screen",
            parameters=settings.parameters(self._files.parameters(name)),
            remappings=self._files.remappings(name, renames) + renames,
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return BioboxLaunch(PackageFiles()).description()
