"""The CAN system of the rover, the one launch file for it: the driver and the manager of every bus,
and one supervisor that brings the drivers up and shows which bus and board is healthy.

ros2 launch rover_can_bus can.launch.py                                  # every bus
ros2 launch rover_can_bus can.launch.py buses:=<bus>                       # one bus
ros2 launch rover_can_bus can.launch.py buses:=<bus> channel:=<interface>   # another interface
ros2 launch rover_can_bus can.launch.py channel:=<bus>=<interface>,<bus>=<interface>
ros2 launch rover_can_bus can.launch.py boards:=<board>,<board> composed:=false
ros2 launch rover_can_bus can.launch.py supervisor:=false              # drivers bring themselves up

This launch is for the frames and the health of the buses only. The board nodes are
started by rover_can_boards boards.launch.py, and talk to the drivers over the rx and tx topic of
each board. The CAN interfaces have to be up first (setup_can.sh).

With the supervisor, the drivers start with autostart false and the supervisor configures and
activates them one bus after the other; without it each driver activates itself. The buses, boards,
driver and manager names, the settings files and the values of this launch come from configs/can
(rover_configs); each node loads the names file, then its settings file, then the file of
share/rover_configs/ros. can_supervisor, can_manager and can_bus are C++ and take their values
live: ros2 param set changes the live ones at once and rebuilds the node for the others.
"""

from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from rover_configs import CanSelection, LaunchFiles
from rover_configs.can_parameters import SupervisorParameters
from rover_node_kit.launch.settings_files import SettingsFiles

SETTINGS = ("topics", "can_params", "manager_params", "supervisor_params")


class CanLaunch:
    """The CAN launch: its arguments, and the drivers, managers and supervisor they select.

    Example:
        ros2 launch rover_can_bus can.launch.py buses:=<bus> channel:=<interface>
    """

    def __init__(self):
        self._values = LaunchFiles.can_launch()

    def description(self):
        """Declare the arguments, then start what they ask for."""
        arguments = [
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in self._arguments()
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self._start)])

    def _arguments(self):
        return [
            ("buses", "", "comma list of the buses to start, empty: every bus of configs/can"),
            (
                "channel",
                "",
                "CAN interface for one bus, or <bus>=<interface> pairs separated by commas; "
                "empty: those of configs/can/buses.yaml",
            ),
            ("boards", "", "comma list of the boards started running, the others stay stopped"),
            ("composed", "true", "drivers in one component container, false: a process each"),
            ("respawn", "true", "restart a process when it dies"),
            ("manager", "true", "start can_manager of each bus, without it no board is judged"),
            (
                "supervisor",
                "true",
                "start can_supervisor: it activates the drivers and shows health",
            ),
            ("topics", "", "names of the CAN topics and services, empty: the file of configs/can"),
            ("can_params", "", "settings of every driver, empty: the file of configs/can"),
            ("manager_params", "", "settings of every can_manager, empty: the file of configs/can"),
            (
                "supervisor_params",
                "",
                "settings of can_supervisor, empty: the file of configs/can",
            ),
        ]

    def _start(self, context):
        """The actions for the arguments; refuses an unknown name or a stale settings file."""

        def value(name):
            text = LaunchConfiguration(name).perform(context)
            return text or (LaunchFiles.can_file(name) if name in SETTINGS else "")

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
            actions.append(self._supervisor(files, selection, value, flags))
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
            package="rover_can_bus",
            executable="can_manager",
            name=bus.manager,
            parameters=found,
            output="screen",
            respawn=flags["respawn"],
            respawn_delay=self._values["respawn_delay"],
        )

    def _drivers(self, drivers, flags):
        """The drivers in one component container, or each as a process of its own."""
        if flags["composed"]:
            return self._container(drivers, flags["respawn"], 0)
        return [
            Node(
                package="rover_can_bus",
                executable="can_bus",
                name=bus.driver,
                parameters=parameters,
                output="screen",
                respawn=flags["respawn"],
                respawn_delay=self._values["respawn_delay"],
            )
            for bus, parameters in drivers
        ]

    def _container(self, drivers, respawn, restarts):
        """One component container, a load of each driver into it, and what starts the next
        container when this one dies."""
        # A new name after each death: the dead container's services stay listed for a while, and a
        # load request sent to them is never answered.
        container = self._values["container"]
        name = f"{container}_{restarts}" if restarts else container
        process = ComposableNodeContainer(
            package="rclcpp_components",
            executable="component_container",
            name=name,
            namespace="",
            composable_node_descriptions=[],
            output="screen",
        )
        # One load for each driver. The loads of one action go out one after the other and wait for
        # each answer without end, so a lost answer for can0 would leave can1 without its driver.
        loads = [
            LoadComposableNodes(
                target_container=name,
                composable_node_descriptions=[
                    ComposableNode(
                        package="rover_can_bus",
                        plugin="rover_can_bus::CanBusNode",
                        name=bus.driver,
                        parameters=parameters,
                        extra_arguments=[{"use_intra_process_comms": True}],
                    )
                ],
            )
            for bus, parameters in drivers
        ]
        if not respawn:
            return [process, *loads]

        def restart(event, context):
            if context.is_shutdown:
                return []
            again = OpaqueFunction(
                function=lambda _: self._container(drivers, respawn, restarts + 1)
            )
            return [TimerAction(period=self._values["respawn_delay"], actions=[again])]

        return [
            RegisterEventHandler(OnProcessExit(target_action=process, on_exit=restart)),
            process,
            *loads,
        ]

    def _supervisor(self, files, selection, value, flags):
        """The supervisor of the buses started. Its settings file is followed by the buses, boards
        and layouts of configs/ that rover_configs wrote for it, then the values of this launch."""
        node = LaunchFiles.node_of(value("supervisor_params"))
        values = {
            "buses": ",".join(bus.name for bus in selection.buses),
            "manager_expected": flags["manager"],
            "irq_priority": self._irq_priority(value("can_params")),
        }
        hashes = self._launch_hashes()
        if hashes:
            values["board_hash"] = hashes
        values["bus"] = self._manager_names(value("topics"), selection.buses)
        return Node(
            package="rover_can_bus",
            executable="can_supervisor",
            name=node,
            parameters=[
                value("topics"),
                value("supervisor_params"),
                files.node(node),
                LaunchFiles.override(node, values),
            ],
            output="screen",
            respawn=flags["respawn"],
            respawn_delay=self._values["respawn_delay"],
        )

    @staticmethod
    def _manager_names(names_file, buses):
        """{bus: {name: value}}: how the supervisor reaches each bus's manager, from the names file
        of this launch. The generated file holds those of configs/can/names.yaml only."""
        blocks = yaml.safe_load(Path(names_file).read_text(encoding="utf-8"))
        found = {}
        for bus in buses:
            values = blocks[bus.manager]["ros__parameters"]
            found[bus.name] = {key: values[key] for key in SupervisorParameters.MANAGER_NAMES}
        return found

    @staticmethod
    def _irq_priority(driver_file):
        """irq_priority of the driver settings file, which the controller check expects."""
        blocks = yaml.safe_load(Path(driver_file).read_text(encoding="utf-8"))
        return int(blocks[LaunchFiles.node_of(driver_file)]["ros__parameters"]["irq_priority"])

    @staticmethod
    def _launch_hashes():
        """{board: config_hash} of each wheel board, as the launch gives it to <board>_board; {}
        without."""
        try:
            from rover_configs.wheel_boards.parameter_composer import ParameterComposer

            return ParameterComposer.installed().config_hashes()
        except (ImportError, ValueError, OSError, KeyError):
            return {}


def generate_launch_description():
    """Entry point of ros2 launch."""
    return CanLaunch().description()
