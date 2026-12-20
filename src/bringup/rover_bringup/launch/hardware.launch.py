"""The hardware below the control packages: the CAN buses, the board nodes and the Bench.

ros2 launch rover_bringup hardware.launch.py                      # every bus, every board
ros2 launch rover_bringup hardware.launch.py boards:=fr           # one wheel and its bus only
ros2 launch rover_bringup hardware.launch.py boards:=wrist,base   # the arm boards
ros2 launch rover_bringup hardware.launch.py buses:=can0 channel:=can0=vcan0

It includes rover_can_bus can.launch.py (the driver and manager of each bus and the supervisor),
rover_can_boards boards.launch.py (one node and one command mux per board) and rover_bench
bench.launch.py (the action server bench/run, for a person running a board by hand). The buses are
those of buses:=, or the buses of the boards chosen. It starts no controls: on the real rover
mobility.launch.py domain:=real runs beside it, in its own terminal.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from rover_configs import LaunchFiles


def share(package, *parts):
    return str(Path(get_package_share_directory(package), *parts))


def include(package, launch_file, **arguments):
    """The launch file of a package, with the launch arguments that are not empty."""
    source = PythonLaunchDescriptionSource(share(package, "launch", launch_file))
    given = {name: str(value) for name, value in arguments.items() if str(value)}
    return IncludeLaunchDescription(source, launch_arguments=given.items())


class HardwareLaunch:
    """The buses, the board nodes and the Bench, as the arguments choose them.

    Example:
        ros2 launch rover_bringup hardware.launch.py boards:=fr
    """

    def description(self):
        """Declare the arguments, then start what they ask for."""
        arguments = [
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in self._arguments()
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self._start)])

    @staticmethod
    def _arguments():
        return [
            ("boards", "", "boards from configs/can, comma separated, empty: every board"),
            ("buses", "", "buses from configs/can, empty: the buses of the boards chosen"),
            ("channel", "", "CAN interface, or <bus>=<interface> pairs, as can.launch.py"),
            ("supervisor", "true", "false: each driver activates itself"),
            ("respawn", "true", "restart a process when it dies"),
            ("params", "", "parameter files of the board nodes, comma separated"),
            ("overrides", "", "one file of blocks under node names for the board nodes"),
        ]

    @staticmethod
    def _names(text):
        return [word.strip() for word in text.split(",") if word.strip()]

    def buses_of(self, boards, files):
        """The buses that carry the boards named, in the order of configs/can; every bus with
        boards for none. RuntimeError for a name that is no board."""
        known = {board.name: board.bus for board in files.boards()}
        unknown = [name for name in boards if name not in known]
        if unknown:
            raise RuntimeError(
                f"boards: not a board: {', '.join(unknown)}; "
                f"the boards are {', '.join(sorted(known))}"
            )
        wanted = {known[name] for name in boards}
        return [bus.name for bus in files.buses() if not boards or bus.name in wanted]

    def _start(self, context):
        def value(name):
            return LaunchConfiguration(name).perform(context)

        boards = self._names(value("boards"))
        buses = self._names(value("buses")) or self.buses_of(boards, LaunchFiles())
        return [
            include(
                "rover_can_bus",
                "can.launch.py",
                buses=",".join(buses),
                channel=value("channel"),
                supervisor=value("supervisor"),
                respawn=value("respawn"),
            ),
            include(
                "rover_can_boards",
                "boards.launch.py",
                boards=",".join(boards),
                respawn=value("respawn"),
                params=value("params"),
                overrides=value("overrides"),
            ),
            include("rover_bench", "bench.launch.py", respawn=value("respawn")),
        ]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return HardwareLaunch().description()
