"""The launch description of the board nodes of one side, shared by the launch files of
rover_actuators and rover_sensors.

Imported by launch files only, never by rover_configs itself, so that the package stays usable
without a ROS launch installation.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rover_configs.board_nodes import DIRECTIONS, BoardNodes
from rover_configs.launch_files import CAN_SETTINGS, LaunchFiles

RESPAWN_DELAY = 2.0  # s


class BoardLaunch:
    """Every board node of one side as a process of its own, <board>_<side>, or those of the
    boards named. Each node gets the block of its class in the settings files under its own name.

    Args:
        package: rover_actuators or rover_sensors, whose config/ holds the settings files.
        side: actuator or sensor.
        settings: launch argument -> file name in the package's config/, for each argument that
            names a settings file (arm_params -> arm.yaml).
        topics: the file of the CAN topic names, configs/can/names.yaml.
        check: called with value(argument) before anything starts; raises to stop the launch.

    Example:
        BoardLaunch(
            "rover_actuators", "actuator", {"arm_params": "arm.yaml"}, topics, check
        ).description()
    """

    def __init__(self, package, side, settings, topics, check=lambda value: None):
        self._package = package
        self._side = side
        self._settings = settings
        self._topics = topics
        self._check = check

    def description(self):
        """The launch arguments, then the nodes."""
        arguments = [
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in self._arguments()
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self._start)])

    def _arguments(self):
        share = Path(get_package_share_directory(self._package)) / "config"
        found = [
            ("boards", "", "boards to start, e.g. shoulder, empty: every board (configs/can)"),
            ("respawn", "true", "restart a node when it dies"),
            ("topics", str(self._topics), "names of the CAN topics and services"),
            *(
                (name, str(share / file), f"settings of {name.removesuffix('_params')} nodes")
                for name, file in self._settings.items()
            ),
        ]
        if self._side in DIRECTIONS:
            found.append(
                (
                    f"{self._side}_directions",
                    str(share / "directions.yaml"),
                    "which way every axis turns",
                )
            )
        return found

    def _start(self, context):
        def value(name):
            # an empty CAN file argument, as can.launch.py declares it, takes the configs/can file
            text = LaunchConfiguration(name).perform(context)
            return text or (LaunchFiles.can_file(name) if name in CAN_SETTINGS else text)

        self._check(value)
        respawn = value("respawn").lower()
        if respawn not in ("true", "false"):
            raise RuntimeError(f"respawn must be true or false, got '{respawn}'")
        boards = [b.strip() for b in value("boards").split(",") if b.strip()]
        found = BoardNodes()
        return [
            Node(
                package=node.package,
                executable=node.executable,
                name=node.name,
                parameters=found.parameters(node, value),
                output="screen",
                respawn=respawn == "true",
                respawn_delay=RESPAWN_DELAY,
            )
            for node in found.select(self._side, boards)
        ]
