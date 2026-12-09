"""Start the actuator nodes of the rover's boards: wheels, wrist, link base, gripper and ODrives.

ros2 launch rover_actuators actuators.launch.py
ros2 launch rover_actuators actuators.launch.py boards:=wrist,gripper

`boards:=` takes board names of configs/can/nodes.yaml and starts the nodes that serve them. Which
bus carries a board is configs/'s business: the nodes only publish can/<board>/tx. The CAN driver
and manager are rover_can's: ros2 launch rover_can can.launch.py starts them. The nodes here talk
to them over the topics can/<board>/rx and tx, not inside one process.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from rover_configs.board_launch import BoardLaunch
from rover_node_kit.launch.settings_files import SettingsFiles

PACKAGE = "rover_actuators"
TOPICS = Path(get_package_share_directory("rover_can")) / "config" / "can_topics.yaml"
SETTINGS = {"wheel_params": "wheels.yaml", "arm_params": "arm.yaml"}


class ActuatorsLaunch:
    """The launch description of the actuator nodes."""

    def description(self):
        """Arguments boards, respawn, topics, wheel_params, arm_params and actuator_directions."""
        return BoardLaunch(PACKAGE, "actuator", SETTINGS, TOPICS, self._check).description()

    @staticmethod
    def _check(value):
        """Refuse files with a block of a node that is gone, or a direction that does not exist."""
        files = [value(name) for name in ("topics", *SETTINGS)]
        directions = value("actuator_directions")
        SettingsFiles.refuse_renamed_nodes([*files, directions])
        shipped = Path(get_package_share_directory(PACKAGE)) / "config" / "directions.yaml"
        SettingsFiles.refuse_unknown_settings(directions, shipped)


def generate_launch_description():
    """Entry point of ros2 launch."""
    return ActuatorsLaunch().description()
