"""Start this package's drive nodes alone: values from configs/mobility/nodes/, names from config/.

ros2 launch rover_drive_control mobility_nodes.launch.py
ros2 launch rover_drive_control mobility_nodes.launch.py model:=true
ros2 launch rover_drive_control mobility_nodes.launch.py nodes:=swerve_kinematics

Needs an adapter that gives mobility/joint_states. Without the brake node the drive counts the
brake as released and moves on the first command, with no way to brake. The whole stack of a target
is started by rover_bringup mobility.launch.py, which also sets the arguments params, late_params,
names and use_sim_time of NodeSettings in rover_node_kit. A node's files are the rover limits, its
own file (configs/mobility/nodes/), then those arguments.
"""

from functools import partial

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_drive_control.settings import NODE_FILES, PACKAGE, PackageFiles
from rover_node_kit.launch.node_settings import NodeSettings
from rover_node_kit.launch.restartable_node import RestartableNode


class MobilityNodesLaunch:
    """The launch description of the drive nodes."""

    DEFAULT = "swerve_kinematics,wheel_controller,wheel_odometry"

    def __init__(self, files):
        self._files = files

    def description(self):
        """Argument nodes, the four NodeSettings ones, then the nodes."""
        arguments = [
            DeclareLaunchArgument(
                "nodes", default_value=self.DEFAULT, description="drive nodes to start, commas"
            ),
        ]
        return LaunchDescription(
            [*arguments, *NodeSettings.arguments(), OpaqueFunction(function=self._start)]
        )

    def _start(self, context):
        settings = NodeSettings.read(context)
        names = NodeSettings.split(LaunchConfiguration("nodes").perform(context))
        unknown = set(names) - set(NODE_FILES)
        if unknown:
            raise RuntimeError(f"not a drive node: {', '.join(sorted(unknown))}")
        wanted = (partial(self._node, name, settings) for name in dict.fromkeys(names))
        return [action for make in wanted for action in RestartableNode.actions(make)]

    def _node(self, name, settings):
        return Node(
            package=PACKAGE,
            executable=name,
            name=name,
            output="screen",
            parameters=settings.parameters(self._files.parameters(name)),
            remappings=self._files.remappings(name, settings.renames) + list(settings.renames),
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return MobilityNodesLaunch(PackageFiles()).description()
