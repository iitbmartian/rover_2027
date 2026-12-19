"""The board nodes, each with the command mux in front of it.

Per board: <board>_board (stm32_board_node or odrive_axis_node) and <board>_command_mux
(stm32_command_mux or odrive_command_mux), which picks the controls or the Bench.

ros2 launch rover_can_boards boards.launch.py                    # every board
ros2 launch rover_can_boards boards.launch.py boards:=fr,wrist   # two boards
ros2 launch rover_can_boards boards.launch.py params:=<file>     # parameter files of the nodes
ros2 launch rover_can_boards boards.launch.py overrides:=<file>  # blocks under node names, last

`boards:=` takes board names of configs/can; an unknown name is refused with the known ones. The
nodes talk to the CAN drivers over can/<board>/rx and tx, so the drivers are rover_can_bus's:
`ros2 launch rover_can_bus can.launch.py`, or both with
`ros2 launch rover_bringup hardware.launch.py`.
"""

from dataclasses import dataclass

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_configs import LaunchFiles
from rover_configs.board_node_parameters import BoardNodeParameters
from rover_configs.command_mux_parameters import CommandMuxParameters
from rover_configs.wheel_boards.parameter_composer import ParameterComposer


@dataclass(frozen=True)
class BoardEntry:
    """One node to start: its name, its program and the parameter files it loads.

    BoardEntry("fr_board", "stm32_board_node", ("/path/fr_board.yaml",))
    """

    node: str
    program: str
    parameters: tuple


class BoardList:
    """The boards of the rover and what their nodes are started with, all from rover_configs: the
    boards of configs/can/boards.yaml, the programs of each by the message pair of its class, and
    the parameter file rover_configs wrote for each node. Files of `params` and then `overrides`
    follow.

    Example:
        entries = BoardList(params=["boards.yaml"]).of(["fr", "wrist"])
    """

    def __init__(self, params=(), overrides=""):
        self._files = LaunchFiles()
        self._parameters = BoardNodeParameters(self._files.config)
        self._muxes = CommandMuxParameters(self._files.config)
        self._params = tuple(params)
        self._overrides = overrides

    def known(self):
        """The names of every board."""
        return [board.name for board in self._files.boards()]

    def of(self, names):
        """The board node and the mux of each board named, every board for none; ValueError for an
        unknown one."""
        known = self.known()
        unknown = [name for name in names if name not in known]
        if unknown:
            raise ValueError(
                f"not a board: {', '.join(unknown)}; the boards are {', '.join(sorted(known))}"
            )
        chosen = names or known
        hashes = self._config_hashes()
        return [entry for name in chosen for entry in (self._board(name, hashes), self._mux(name))]

    def _mux(self, name):
        files = [self._files.node(f"{name}_command_mux"), *self._params]
        if self._overrides:
            files.append(self._overrides)
        return BoardEntry(f"{name}_command_mux", self._muxes.program_of(name), tuple(files))

    def _board(self, name, hashes):
        files = [self._files.node(f"{name}_board"), *self._params]
        keys = self._parameters.hashed(name)
        if keys and name in hashes:
            files.append(LaunchFiles.override(f"{name}_board", dict.fromkeys(keys, hashes[name])))
        if self._overrides:
            files.append(self._overrides)
        return BoardEntry(f"{name}_board", self._parameters.program_of(name), tuple(files))

    @staticmethod
    def _config_hashes():
        """{board: config_hash} of the boards that report one, {} where it cannot be computed."""
        try:
            return ParameterComposer.installed().config_hashes()
        except (ImportError, ValueError, OSError, KeyError):
            return {}


class BoardsLaunch:
    """The launch description of the board nodes.

    Example:
        ros2 launch rover_can_boards boards.launch.py boards:=fr,fl
    """

    def description(self):
        """Declare the arguments, then start the nodes they select."""
        arguments = [
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in self._arguments()
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self._start)])

    @staticmethod
    def _arguments():
        return [
            ("boards", "", "comma list of boards to start, empty: every board of configs/can"),
            ("respawn", "true", "restart a node when it dies"),
            ("params", "", "parameter files of the nodes, comma separated, a block for each node"),
            ("overrides", "", "one file of blocks under node names, loaded last by every node"),
        ]

    @staticmethod
    def _start(context):
        def value(name):
            return LaunchConfiguration(name).perform(context)

        respawn = value("respawn").lower()
        if respawn not in ("true", "false"):
            raise RuntimeError(f"respawn must be true or false, got '{respawn}'")
        names = [word.strip() for word in value("boards").split(",") if word.strip()]
        params = [word.strip() for word in value("params").split(",") if word.strip()]
        try:
            entries = BoardList(params, value("overrides")).of(names)
        except ValueError as error:
            raise RuntimeError(f"boards: {error}") from error
        return [
            Node(
                package="rover_can_boards",
                executable=entry.program,
                name=entry.node,
                parameters=list(entry.parameters),
                output="screen",
                respawn=respawn == "true",
                respawn_delay=LaunchFiles.can_launch()["respawn_delay"],
            )
            for entry in entries
        ]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return BoardsLaunch().description()
