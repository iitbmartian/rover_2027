"""The board nodes: one <board>_board per board, stm32_board_node or odrive_axis_node.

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

RESPAWN_DELAY = 2.0  # s


@dataclass(frozen=True)
class BoardEntry:
    """One board node to start: the board, its program and the parameter files it loads.

    BoardEntry("fr", "stm32_board_node", ("/path/fr_board.yaml",))
    """

    name: str
    program: str
    parameters: tuple

    @property
    def node(self):
        """The name of the node."""
        return f"{self.name}_board"


class BoardList:
    """The boards of the rover and what each is started with. This is the one place that knows where
    the boards and their parameters come from.

    Today the boards come from the nodes of configs/can and the parameter files from the launch
    argument `params`. The boards and their per-board files come from rover_configs once it writes
    each node's parameters from configs/can/boards.yaml, and only `of` changes.

    Example:
        entries = BoardList(params=["boards.yaml"]).of(["fr", "wrist"])
    """

    ODRIVE = "odrive_axis_node"
    STM32 = "stm32_board_node"

    def __init__(self, params=(), overrides=""):
        self._files = LaunchFiles()
        self._params = tuple(params)
        self._overrides = overrides

    def known(self):
        """{board: class} of every board."""
        return {board.name: board.class_name for board in self._files.boards()}

    def of(self, names):
        """The entries for the boards named, every board for none; ValueError for an unknown one."""
        known = self.known()
        unknown = [name for name in names if name not in known]
        if unknown:
            raise ValueError(
                f"not a board: {', '.join(unknown)}; the boards are {', '.join(sorted(known))}"
            )
        chosen = names or list(known)
        parameters = (*self._params, *([self._overrides] if self._overrides else []))
        return [BoardEntry(name, self._program(known[name]), parameters) for name in chosen]

    @classmethod
    def _program(cls, board_class):
        return cls.ODRIVE if board_class == "odrive" else cls.STM32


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
                respawn_delay=RESPAWN_DELAY,
            )
            for entry in entries
        ]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return BoardsLaunch().description()
