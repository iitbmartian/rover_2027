"""How `rover help` groups the commands: by what a person wants to do.

The index of command_index.py keeps the groups of the code; this is the view for a person. The
commands the processes replace sit in a last group, each with what to use now.

Example:
    >>> [group.title for group in HelpLayout(index).groups()][0]
    'Run the rover'
"""

from dataclasses import dataclass

from commands.base import WORD


@dataclass(frozen=True)
class Placement:
    """Where one form of a command is shown. usage and summary replace the form's own."""

    group: str
    command: str
    form: int = 0
    usage: str = ""
    summary: str = ""
    replaced_by: str = ""
    examples: tuple = ()


@dataclass(frozen=True)
class Row:
    """One line of the rich help."""

    command: str
    usage: str
    summary: str
    description: str
    examples: tuple
    replaced_by: str = ""

    @property
    def older(self) -> bool:
        return bool(self.replaced_by)

    @property
    def words(self) -> list:
        """The fixed words after `rover` that start the usage, `bag record` for bag record."""
        found = []
        for word in self.usage.split():
            if word.startswith("-") or "|" in word or not WORD.fullmatch(word):
                break
            found.append(word)
        return found or [self.command]


@dataclass(frozen=True)
class Group:
    title: str
    rows: tuple

    @property
    def older(self) -> bool:
        return all(row.older for row in self.rows)


RUN, TOOLS, SIM = "Run the rover", "Rover tools", "Simulator"
BUILD, ROS2, HELP = "Build and test", "ROS 2", "Help"
OLDER = "Older, replaced by the processes"
ORDER = (RUN, TOOLS, SIM, BUILD, ROS2, HELP, OLDER)
FALLBACK = {"Workspace": BUILD, "Quality": BUILD, "Robot": TOOLS, "ROS 2": ROS2, "Help": HELP}

PLACEMENTS = (
    Placement(RUN, "panel"),
    Placement(
        RUN,
        "up",
        0,
        "up [user@pi] [--setup] [--sim gazebo|unity]",
        "open the dashboard: the rover from this laptop",
        examples=("rover up pi@192.168.1.5", "rover up --setup"),
    ),
    Placement(RUN, "up", 1, "up <process ...> [on:<computer>] [name=value]"),
    Placement(RUN, "down", 0, "down [process ...] [--here]"),
    Placement(RUN, "restart", 0, "restart <process ...> [--here]"),
    Placement(RUN, "status", 0, "status [-v] [--watch]"),
    Placement(RUN, "logs"),
    Placement(
        TOOLS, "can", 0, "can status [board ...] [--bus <bus>]", "the state of the CAN buses"
    ),
    Placement(TOOLS, "can", 1),
    Placement(TOOLS, "params", 0, "params watch|apply|diff|save [--target <target>]"),
    Placement(TOOLS, "bag", 0),
    Placement(
        SIM,
        "up",
        1,
        "up <process ...> --sim gazebo|unity|mock",
        "start processes in a simulator",
        examples=("rover up drive --sim gazebo",),
    ),
    Placement(
        SIM,
        "restart",
        0,
        "restart <process ...> --sim gazebo|unity|mock",
        "stop and start again",
        examples=("rover restart drive --sim gazebo",),
    ),
    Placement(
        SIM,
        "status",
        0,
        "status --sim gazebo|unity|mock",
        "the processes of a simulator",
        examples=("rover status --sim unity",),
    ),
    Placement(
        SIM,
        "down",
        0,
        "down --sim gazebo|unity|mock",
        "stop the processes of a simulator",
        examples=("rover down --sim gazebo",),
    ),
    Placement(BUILD, "setup"),
    Placement(BUILD, "build"),
    Placement(BUILD, "create"),
    Placement(BUILD, "check"),
    Placement(BUILD, "test", 0),
    Placement(BUILD, "test", 1),
    Placement(BUILD, "test", 2),
    Placement(BUILD, "test", 3),
    Placement(ROS2, "ros2"),
    Placement(ROS2, "topics"),
    Placement(ROS2, "nodes"),
    Placement(ROS2, "graph"),
    Placement(ROS2, "launch"),
    Placement(ROS2, "bag", 1),
    Placement(HELP, "help"),
    Placement(HELP, "completion"),
    Placement(OLDER, "stack", 0, replaced_by="rover up, status, logs"),
    Placement(OLDER, "can", 0, replaced_by="rover up can"),
    Placement(OLDER, "sim", 0, replaced_by="rover up drive --sim gazebo"),
)


class HelpLayout:
    """The groups of rows of one CommandIndex."""

    def __init__(self, index):
        self._commands = index.commands

    def groups(self) -> list:
        """The Group of each title in ORDER that has a row. Forms nobody placed come last in
        the group of their command."""
        found = {title: [] for title in ORDER}
        placed = set()
        for place in PLACEMENTS:
            command = self._commands.get(place.command)
            if command is None or place.form >= len(command.entries):
                continue
            found[place.group].append(self._row(command, place))
            placed.add((place.command, place.form))
        for name, command in self._commands.items():
            for number in range(len(command.entries)):
                if (name, number) not in placed:
                    found[FALLBACK.get(command.group, TOOLS)].append(
                        self._row(command, Placement("", name, number))
                    )
        return [Group(title, tuple(found[title])) for title in ORDER if found[title]]

    @staticmethod
    def _row(command, place) -> Row:
        form = command.entries[place.form]
        return Row(
            command.name,
            place.usage or form.usage,
            place.summary or form.short,
            form.description,
            place.examples or form.examples,
            place.replaced_by,
        )

    def rows(self) -> list:
        return [row for group in self.groups() for row in group.rows]
