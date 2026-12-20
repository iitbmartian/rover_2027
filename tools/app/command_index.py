"""The list of rover commands. The help and the table of tools/README.md are built from it."""

from commands.completion import CompletionCommand
from commands.create.package import CreateCommand
from commands.help import HelpCommand
from commands.quality.check import CheckCommand
from commands.quality.test import TestCommand
from commands.robot.bench import BenchCommand
from commands.robot.calibrate import CalibrateCommand
from commands.robot.can import CanCommand
from commands.robot.computer import (
    CopyCommand,
    RebootCommand,
    RunCommand,
    ShutdownCommand,
    SyncCommand,
)
from commands.robot.connect import ConnectCommand
from commands.robot.panel import PanelCommand
from commands.robot.params import ParamsCommand
from commands.robot.processes import DownCommand, LogsCommand, RestartCommand, StatusCommand
from commands.robot.sim import SimCommand
from commands.robot.stack import StackCommand
from commands.robot.up import UpCommand
from commands.ros2.bag import BagCommand
from commands.ros2.inspect import ShortcutCommand
from commands.ros2.launch import LaunchCommand
from commands.ros2.passthrough import Ros2Command
from commands.workspace.build import BuildCommand
from commands.workspace.setup import SetupCommand

GROUPS = ("Workspace", "Quality", "Robot", "ROS 2", "Help")
# the order inside a group; the shortcuts of config.yaml follow ros2
COMMANDS = (
    SetupCommand,
    BuildCommand,
    CreateCommand,
    CheckCommand,
    TestCommand,
    SimCommand,
    ConnectCommand,
    RunCommand,
    CopyCommand,
    SyncCommand,
    RebootCommand,
    ShutdownCommand,
    CanCommand,
    StackCommand,
    BenchCommand,
    CalibrateCommand,
    PanelCommand,
    UpCommand,
    DownCommand,
    RestartCommand,
    StatusCommand,
    LogsCommand,
    ParamsCommand,
    Ros2Command,
    LaunchCommand,
    BagCommand,
)


class CommandIndex:
    """Every command of one checkout, by name and by group.

    Example:
        >>> print(CommandIndex(context).text())
    """

    def __init__(self, context):
        self.context = context
        self._commands = {}
        for kind in COMMANDS:
            self._add(kind(context))
            if kind is Ros2Command:
                for name in context.settings.shortcuts.commands:
                    self._add(ShortcutCommand(context, name))
        self._add(HelpCommand(context, self))
        self._add(CompletionCommand(context, self))

    def _add(self, command):
        self._commands[command.name] = command

    @property
    def commands(self) -> dict:
        return dict(self._commands)

    def members(self):
        """(group, [command, ...]) in the order of GROUPS."""
        for group in GROUPS:
            yield group, [c for c in self._commands.values() if c.group == group]

    def groups(self):
        """(group, [(usage, description), ...]) in the order of GROUPS."""
        for group, members in self.members():
            yield group, [row for command in members for row in command.forms]

    def text(self) -> str:
        """The index for the terminal."""
        width = max(len(usage) for _, rows in self.groups() for usage, _ in rows)
        lines = ["usage: rover [--dry-run] <command> [arguments]"]
        for group, rows in self.groups():
            lines += ["", f"{group}:"]
            lines += [f"  {usage:<{width}}  {description}" for usage, description in rows]
        lines += ["", "--dry-run prints what would run. `rover help <command>` explains one."]
        return "\n".join(lines)

    def markdown(self) -> str:
        """The index as it stands in tools/README.md."""
        blocks = []
        for group, rows in self.groups():
            lines = [f"### {group}", "", "| Command | Does |", "|---|---|"]
            for usage, description in rows:
                cells = (f"`{usage}`", description)
                lines.append("| {} | {} |".format(*(c.replace("|", "\\|") for c in cells)))
            blocks.append("\n".join(lines))
        return "\n\n".join(blocks) + "\n"
