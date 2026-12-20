"""Start the arm nodes: values from configs/arm/, names from config/names.yaml.

ros2 launch rover_arm_control arm_nodes.launch.py
ros2 launch rover_arm_control arm_nodes.launch.py nodes:=arm_mode,arm_joint_control

Needs arm/jog from rover_teleop, the brake node and the arm board nodes: their command muxes take
hw/<board>/controls_command, and the nodes give state and health. A launch file that composes the
stack sets the arguments params, late_params, names and use_sim_time of NodeSettings in
rover_node_kit. A node's files are its own (settings.py), then those arguments.
The exact names of configs/arm/names.yaml apply first, then a names:= file may rename them.
"""

from functools import partial

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_arm_control.settings import NODE_FILES, PACKAGE, PackageFiles
from rover_configs import ConfigFiles
from rover_node_kit.launch.node_settings import NodeSettings
from rover_node_kit.launch.restartable_node import RestartableNode


class ArmNodesLaunch:
    """The launch description of the arm nodes."""

    DEFAULT = "arm_mode,arm_joint_control,arm_ik,arm_boards"

    def __init__(self, files, names_file):
        self._files = files
        self._names_file = names_file

    def description(self):
        """Argument nodes, the four NodeSettings ones, then the nodes."""
        nodes = DeclareLaunchArgument(
            "nodes", default_value=self.DEFAULT, description="arm nodes to start, commas"
        )
        return LaunchDescription(
            [nodes, *NodeSettings.arguments(), OpaqueFunction(function=self._start)]
        )

    def _start(self, context):
        settings = NodeSettings.read(context)
        names = NodeSettings.split(LaunchConfiguration("nodes").perform(context))
        unknown = set(names) - set(NODE_FILES)
        if unknown:
            raise RuntimeError(f"not an arm node: {', '.join(sorted(unknown))}")
        renames = self._renames(settings.renames)
        wanted = (partial(self._node, name, settings, renames) for name in dict.fromkeys(names))
        return [action for make in wanted for action in RestartableNode.actions(make)]

    def _renames(self, given):
        """(exact, new) of configs/arm/names.yaml, then of the names:= file."""
        renames = dict(NodeSettings.renames_of(self._names_file))
        renames.update(given)
        return list(renames.items())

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
    return ArmNodesLaunch(PackageFiles(), str(ConfigFiles().path("arm/names.yaml"))).description()
