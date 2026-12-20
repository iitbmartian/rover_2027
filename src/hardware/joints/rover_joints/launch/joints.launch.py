"""Start wheel_joints, the wheels of the real rover as joints.

ros2 launch rover_joints joints.launch.py
ros2 launch rover_joints joints.launch.py params:=/path/one.yaml

It turns the raw states of the four wheel boards into mobility/joint_states, and mobility/effort_cmd
into the duties on hw/<w>/controls_command, so it needs the board nodes of rover_can_boards:
rover_bringup hardware.launch.py starts both. With no controls running it sends zero duty. The
command mux of a board lets the Bench go first.

Its files are wheels.yaml, calibration/sensors.yaml and calibration/filter.yaml of
configs/joints/mobility, then the arguments params, late_params, names and use_sim_time of
NodeSettings in rover_node_kit. A node that was asked to stop comes back, so that a tool can restart
it with new files; one that crashed stays down.
"""

from functools import partial

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from rover_configs import ConfigFiles
from rover_node_kit.launch.node_settings import NodeSettings
from rover_node_kit.launch.restartable_node import RestartableNode
from rover_node_kit.launch.settings_files import SettingsFiles

FILES = (  # below configs/, a later one winning
    "joints/mobility/wheels.yaml",
    "joints/mobility/calibration/sensors.yaml",
    "joints/mobility/calibration/filter.yaml",
)


class JointsLaunch:
    """The launch description of the joint nodes of the real rover."""

    def description(self):
        """The four NodeSettings arguments, then wheel_joints."""
        return LaunchDescription([*NodeSettings.arguments(), OpaqueFunction(function=self._start)])

    def _start(self, context):
        settings = NodeSettings.read(context)
        SettingsFiles.refuse_renamed_nodes(settings.params)
        return RestartableNode.actions(partial(self._wheels, settings))

    @staticmethod
    def _wheels(settings):
        own = [str(ConfigFiles().path(name)) for name in FILES]
        return Node(
            package="rover_joints",
            executable="wheel_joints",
            name="wheel_joints",
            output="screen",
            parameters=settings.parameters(own),
            remappings=list(settings.renames),
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return JointsLaunch().description()
