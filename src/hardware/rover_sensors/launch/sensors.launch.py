"""Start the sensor nodes of the rover's boards: wheels, wrist, link base, gripper and ODrives.

ros2 launch rover_sensors sensors.launch.py
ros2 launch rover_sensors sensors.launch.py boards:=wrist,gripper

Every board of configs/can/nodes.yaml gets its own node, <board>_sensor, all of them the program
board_sensor_node. `boards:=` takes board names and starts the nodes of those boards only. Which
bus carries a board is configs/'s business: the nodes only read can/<board>/rx. The CAN driver
and manager are rover_can's: ros2 launch rover_can can.launch.py starts them. The nodes here talk
to them over the topics can/<board>/rx and tx, not inside one process.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from rover_configs.board_launch import BoardLaunch
from rover_node_kit.launch.settings_files import SettingsFiles

PACKAGE = "rover_sensors"
TOPICS = Path(get_package_share_directory("rover_can")) / "config" / "can_topics.yaml"
SETTINGS = {"wheel_sensor_params": "wheels.yaml", "arm_sensor_params": "arm.yaml"}


class SensorsLaunch:
    """The launch description of the sensor nodes."""

    def description(self):
        """Arguments boards, respawn, topics, wheel_sensor_params, arm_sensor_params and
        sensor_directions."""
        return BoardLaunch(PACKAGE, "sensor", SETTINGS, TOPICS, self._check).description()

    @staticmethod
    def _check(value):
        """Refuse files with a block of a node that is gone, or a direction that does not exist."""
        files = [value(name) for name in ("topics", *SETTINGS)]
        directions = value("sensor_directions")
        SettingsFiles.refuse_renamed_nodes([*files, directions])
        shipped = Path(get_package_share_directory(PACKAGE)) / "config" / "directions.yaml"
        SettingsFiles.refuse_unknown_settings(directions, shipped)


def generate_launch_description():
    """Entry point of ros2 launch."""
    return SensorsLaunch().description()
