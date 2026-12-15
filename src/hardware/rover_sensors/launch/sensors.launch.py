"""Start the sensor nodes of the boards not yet moved to a board node: the ODrives.

ros2 launch rover_sensors sensors.launch.py
ros2 launch rover_sensors sensors.launch.py boards:=shoulder

Every ODrive board of configs/can/boards.yaml gets its own node, <board>_sensor, all of them the
program board_sensor_node. The other boards have their board node, rover_can_boards.
`boards:=` takes board names and starts the nodes of those boards only. Which
bus carries a board is configs/'s business: the nodes only read can/<board>/rx. The CAN driver
and manager are rover_can_bus's: ros2 launch rover_can_bus can.launch.py starts them. The nodes here
talk to them over the topics can/<board>/rx and tx, not inside one process.
"""

from rover_configs import LaunchFiles
from rover_configs.board_launch import BoardLaunch
from rover_node_kit.launch.settings_files import SettingsFiles

PACKAGE = "rover_sensors"
TOPICS = LaunchFiles.can_file("topics")
SETTINGS = {"arm_sensor_params": "arm.yaml"}


class SensorsLaunch:
    """The launch description of the sensor nodes."""

    def description(self):
        """Arguments boards, respawn, topics and arm_sensor_params."""
        return BoardLaunch(PACKAGE, "sensor", SETTINGS, TOPICS, self._check).description()

    @staticmethod
    def _check(value):
        """Refuse files with a block of a node that is gone."""
        SettingsFiles.refuse_renamed_nodes([value(name) for name in ("topics", *SETTINGS)])


def generate_launch_description():
    """Entry point of ros2 launch."""
    return SensorsLaunch().description()
