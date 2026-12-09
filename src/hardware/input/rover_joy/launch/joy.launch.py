"""Run the joystick driver, alone or included by the launch file of the operator input.

ros2 launch rover_joy joy.launch.py
ros2 launch rover_joy joy.launch.py params:=/path/pad.yaml names:=/path/names.yaml

The driver publishes joy. Its settings are config/joy.yaml and its topic name config/names.yaml; a
names file given as an argument adds to that name. It runs on wall time unless use_sim_time:=true.
The arguments params, late_params, names and use_sim_time are those of NodeSettings in
rover_node_kit.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from rover_node_kit.launch.node_settings import NodeSettings


class JoyLaunch:
    """The launch description of the joystick driver."""

    def description(self):
        """The four NodeSettings arguments, then the driver."""
        return LaunchDescription([*NodeSettings.arguments(), OpaqueFunction(function=self._start)])

    @staticmethod
    def _start(context):
        settings = NodeSettings.read(context)
        config = Path(get_package_share_directory("rover_joy")) / "config"
        own = dict(NodeSettings.renames_of(str(config / "names.yaml")))
        renames = {**own, **dict(settings.renames)}  # a name that is given beats the file's
        return [
            Node(
                package="joy",
                executable="joy_node",
                name="joy_node",
                output="screen",
                parameters=settings.parameters([str(config / "joy.yaml")]),
                remappings=list(renames.items()),
            )
        ]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return JoyLaunch().description()
