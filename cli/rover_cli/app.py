"""Reads the command line and runs one command.

usage: rover [--dry-run] <command> [arguments]       rover <command> --help for each
Everything after -- goes to colcon, or for sim to the launch file. ROS is sourced for you.
"""

import argparse
import os
import sys

from .commands.base import Context
from .commands.quality.check import CheckCommand
from .commands.quality.test import TestCommand
from .commands.robot.can import CanCommand
from .commands.robot.sim import SimCommand
from .commands.ros2.bag import BagCommand
from .commands.ros2.inspect import ShortcutCommand
from .commands.ros2.launch import LaunchCommand
from .commands.ros2.passthrough import Ros2Command
from .commands.workspace.build import BuildCommand
from .commands.workspace.new import NewCommand
from .commands.workspace.setup import SetupCommand
from .settings import Settings, SettingsError
from .shell.docker import DockerShell
from .shell.host import Shell
from .shell.ros import RosShell

COMMANDS = (
    SetupCommand,
    BuildCommand,
    TestCommand,
    CheckCommand,
    NewCommand,
    SimCommand,
    CanCommand,
    Ros2Command,
    LaunchCommand,
    BagCommand,
)


class App:
    """The command line of one checkout. platform is os.name: "nt" runs in the container.

    Example:
        >>> App(repo, "posix").run(["--dry-run", "build"])
        $ colcon build --symlink-install
        0
    """

    def __init__(self, repo, platform=os.name):
        self._repo = repo
        self._platform = platform
        self._settings = Settings.load(repo / "cli" / "config.yaml")

    def run(self, argv) -> int:
        context = self._context(self._dry_run(argv))
        commands = {c.name: c for c in (kind(context) for kind in COMMANDS)}
        for name in self._settings.shortcuts.commands:
            commands[name] = ShortcutCommand(context, name)
        args = self._parse(commands, argv)
        command = commands[args.command]
        if self._platform == "nt" and not command.on_host:
            words = argv[argv.index(args.command) :]
            return self._docker(context).forward(words)
        return command.run(args)

    def _docker(self, context):
        settings = self._settings
        outputs = (f"{settings.paths.results}/{settings.test.report}", settings.bag.folder)
        variable = settings.container.host_variable
        return DockerShell(context.shell, context.path("container"), outputs, variable)

    def _context(self, dry_run):
        shell = Shell(self._repo, dry_run)
        python = sys.executable if self._platform == "nt" else "python3"
        ros = RosShell(shell, self._settings.ros)
        return Context(self._repo, self._settings, shell, ros, python)

    @staticmethod
    def _dry_run(argv):
        """--dry-run counts before the command word, later words belong to the command."""
        first = next((i for i, word in enumerate(argv) if not word.startswith("-")), len(argv))
        return "--dry-run" in argv[:first]

    @staticmethod
    def _parse(commands, argv):
        parser = argparse.ArgumentParser(
            prog="rover", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
        )
        parser.add_argument("--dry-run", action="store_true", help="print the commands only")
        subparsers = parser.add_subparsers(dest="command", required=True)
        for name, command in commands.items():
            sub = subparsers.add_parser(name, help=command.help, add_help=not command.passthrough)
            command.arguments(sub)

        start = next((i for i, word in enumerate(argv) if word in commands), None)
        if start is not None and commands[argv[start]].passthrough:
            args = parser.parse_args(argv[: start + 1])
            args.words, args.extra = argv[start + 1 :], []
            return args
        split = argv.index("--") if "--" in argv else len(argv)
        args, rest = parser.parse_known_args(argv[:split])
        # `test sim --report <package>`: argparse leaves names that follow an option
        if rest and (args.command != "test" or any(word.startswith("-") for word in rest)):
            parser.error(f"unrecognized arguments: {' '.join(rest)}")
        if rest:
            args.targets += rest
        args.extra = argv[split + 1 :]
        return args


def main(repo) -> int:
    try:
        return App(repo).run(sys.argv[1:])
    except SettingsError as error:
        sys.exit(str(error))
    except KeyboardInterrupt:
        return 130
