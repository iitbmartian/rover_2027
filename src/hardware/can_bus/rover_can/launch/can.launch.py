"""The CAN system of the rover, the one launch file for it: the driver and the manager of every bus,
and one supervisor that brings the drivers up and shows which bus and board is healthy.

ros2 launch rover_can can.launch.py                                  # every bus
ros2 launch rover_can can.launch.py buses:=can1                      # one bus
ros2 launch rover_can can.launch.py buses:=can0 channel:=vcan0       # a virtual interface
ros2 launch rover_can can.launch.py channel:=can0=vcan0,can1=vcan0   # both on vcan0 (tests)
ros2 launch rover_can can.launch.py boards:=fr,fl composed:=false
ros2 launch rover_can can.launch.py supervisor:=false                # drivers bring themselves up

This launch is for the frames and the health of the buses only. The sensor and actuator nodes of the
boards are started by rover_actuators actuators.launch.py and rover_sensors sensors.launch.py, and
talk to the drivers over the topics can/<board>/rx and tx. The CAN interfaces have to be up first
(setup_can.sh).

With the supervisor, the drivers start with autostart false and the supervisor configures and
activates them one bus after the other; without it each driver activates itself. The buses, boards,
driver and manager names come from configs/ (rover_configs); each node loads can_topics.yaml, then
its settings file, then the file of share/rover_configs/ros.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from rover_configs import CanSelection, LaunchFiles
from rover_node_kit.launch.settings_files import SettingsFiles

RESPAWN_DELAY = 2.0  # s
SETTINGS = ("topics", "can_params", "manager_params", "supervisor_params")


class CanLaunch:
    """The CAN launch: its arguments, and the drivers, managers and supervisor they select.

    Example:
        ros2 launch rover_can can.launch.py buses:=can0 channel:=vcan0
    """

    def __init__(self):
        self._config = Path(get_package_share_directory("rover_can")) / "config"
        self._configs = Path(get_package_share_directory("rover_configs")) / "can"

    def description(self):
        """Declare the arguments, then start what they ask for."""
        arguments = [
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in self._arguments()
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self._start)])

    def _arguments(self):
        return [
            ("buses", "", "buses to start, e.g. can0 or can0,can1, empty: every bus (configs/can)"),
            (
                "channel",
                "",
                "CAN interface (tests: vcan0): one name for one bus, or bus=interface pairs, "
                "e.g. can0=vcan0,can1=vcan0; empty: those of configs/can/buses.yaml",
            ),
            ("boards", "", "boards running from the start, e.g. fr,fl, the rest stay stopped"),
            ("composed", "true", "drivers in one component container, false: a process each"),
            ("respawn", "true", "restart a process when it dies"),
            ("manager", "true", "start can_manager of each bus, without it no board is judged"),
            (
                "supervisor",
                "true",
                "start can_supervisor: it activates the drivers and shows health",
            ),
            (
                "topics",
                str(self._config / "can_topics.yaml"),
                "names of the CAN topics and services",
            ),
            ("can_params", str(self._configs / "driver.yaml"), "settings of every driver"),
            (
                "manager_params",
                str(self._configs / "manager.yaml"),
                "settings of every can_manager",
            ),
            (
                "supervisor_params",
                str(self._config / "can_supervisor.yaml"),
                "settings of can_supervisor",
            ),
        ]

    def _start(self, context):
        """The actions for the arguments; refuses an unknown name or a stale settings file."""

        def value(name):
            return LaunchConfiguration(name).perform(context)

        SettingsFiles.refuse_renamed_nodes(value(name) for name in SETTINGS)
        flags = {
            name: self._flag(value, name)
            for name in ("composed", "respawn", "manager", "supervisor")
        }
        files = LaunchFiles()
        selection = CanSelection(files, value("buses"), value("channel"), value("boards"))
        actions = []
        if flags["manager"]:
            actions += [
                self._manager(files, selection, bus, value, flags) for bus in selection.buses
            ]
        drivers = [
            (bus, self._driver_files(files, selection, bus, value, flags))
            for bus in selection.buses
        ]
        actions += self._drivers(drivers, flags)
        if flags["supervisor"]:
            actions.append(self._supervisor(selection, value, flags))
        return actions

    @staticmethod
    def _flag(value, name):
        text = value(name).lower()
        if text not in ("true", "false"):
            raise RuntimeError(f"{name} must be true or false, got '{text}'")
        return text == "true"

    @staticmethod
    def _channel_values(selection, bus):
        return {"channel": selection.channel(bus.name)} if selection.channel(bus.name) else {}

    def _driver_files(self, files, selection, bus, value, flags):
        """Settings, configs and the values this launch sets: the interface, boards, autostart."""
        values = self._channel_values(selection, bus)
        if selection.boards(bus.name):
            values["start_boards"] = selection.boards(bus.name)
        if flags["supervisor"]:
            values["autostart"] = False  # the supervisor activates the driver
        found = [value("topics"), *files.driver(bus, value("can_params"))]
        return found + ([files.override(bus.driver, values)] if values else [])

    def _manager(self, files, selection, bus, value, flags):
        values = self._channel_values(selection, bus)
        found = [value("topics"), *files.manager(bus, value("manager_params"))]
        found += [files.override(bus.manager, values)] if values else []
        return Node(
            package="rover_can",
            executable="can_manager",
            name=bus.manager,
            parameters=found,
            output="screen",
            respawn=flags["respawn"],
            respawn_delay=RESPAWN_DELAY,
        )

    def _drivers(self, drivers, flags):
        """The drivers in one component container, or each as a process of its own."""
        if flags["composed"]:
            return self._container(drivers, flags["respawn"], 0)
        return [
            Node(
                package="rover_can",
                executable="can_bus",
                name=bus.driver,
                parameters=parameters,
                output="screen",
                respawn=flags["respawn"],
                respawn_delay=RESPAWN_DELAY,
            )
            for bus, parameters in drivers
        ]

    def _container(self, drivers, respawn, restarts):
        """One component container with every driver, and what starts the next one when it dies."""
        # A new name after each death: the dead container's services stay listed for a while, and a
        # load request sent to them is never answered.
        name = f"can_container_{restarts}" if restarts else "can_container"
        process = ComposableNodeContainer(
            package="rclcpp_components",
            executable="component_container",
            name=name,
            namespace="",
            composable_node_descriptions=[
                ComposableNode(
                    package="rover_can",
                    plugin="rover_can::CanBusNode",
                    name=bus.driver,
                    parameters=parameters,
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
                for bus, parameters in drivers
            ],
            output="screen",
        )
        if not respawn:
            return [process]

        def restart(event, context):
            if context.is_shutdown:
                return []
            again = OpaqueFunction(
                function=lambda _: self._container(drivers, respawn, restarts + 1)
            )
            return [TimerAction(period=RESPAWN_DELAY, actions=[again])]

        return [
            RegisterEventHandler(OnProcessExit(target_action=process, on_exit=restart)),
            process,
        ]

    def _supervisor(self, selection, value, flags):
        """can_supervisor of the buses started; it needs the names file and the driver settings."""
        values = {
            "topics_file": value("topics"),
            "driver_file": value("can_params"),
            "buses": ",".join(bus.name for bus in selection.buses),
            "manager_expected": flags["manager"],
        }
        return Node(
            package="rover_can",
            executable="can_supervisor",
            name="can_supervisor",
            parameters=[
                value("topics"),
                value("supervisor_params"),
                LaunchFiles.override("can_supervisor", values),
            ],
            output="screen",
            respawn=flags["respawn"],
            respawn_delay=RESPAWN_DELAY,
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return CanLaunch().description()
