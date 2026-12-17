"""Reads the command line and runs one command.

usage: rover [--dry-run] <command> [arguments]       rover help <command> for each
Everything after -- goes to colcon, or for sim to the launch file. ROS is sourced for you.
"""

import argparse
import os
import sys

from commands.base import Context
from shell.docker import DockerShell
from shell.host import Shell
from shell.ros import RosShell

from .command_index import CommandIndex
from .errors import ErrorReport, RoverParser
from .output import rich_wanted
from .settings import Settings, SettingsError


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
        self._settings = Settings.load(repo / "tools" / "config.yaml")

    def run(self, argv) -> int:
        context = self._context(self._dry_run(argv))
        index = CommandIndex(context)
        commands = index.commands
        if not argv and self._menu_wanted():
            return self._menu(index)
        if all(word in ("--dry-run", "-h", "--help") for word in argv):
            argv = ["help"]
        args = self._parse(commands, argv)
        command = commands[args.command]
        if self._platform == "nt" and not command.on_host:
            words = argv[argv.index(args.command) :]
            return self._docker(context).forward(words)
        return command.run(args)

    def _menu_wanted(self):
        """The menu opens on a posix terminal with rich; elsewhere `rover` prints the help."""
        return self._platform == "posix" and sys.stdin.isatty() and rich_wanted()

    def _menu(self, index):
        from .header import Header
        from .menu import KeyReader, Menu

        context = index.context
        header = Header(self._repo, context.settings.levels).text()
        return Menu(index, self.run, KeyReader(), status=self._status(context), header=header).run()

    @staticmethod
    def _status(context):
        """The rows of the level tree for the top of the menu, or None when they are not there."""

        def read():
            from commands.robot.levels import LevelSession

            try:
                built = LevelSession(context, plain=True)
                return ("", built.session.rows()) if built.session else None
            except (Exception, SystemExit):
                return None

        return read

    def _docker(self, context):
        settings = self._settings
        outputs = (f"{settings.paths.results}/{settings.test.report}", settings.bag.folder)
        variable = settings.container.host_variable
        container, launcher = context.path("container"), settings.paths.launcher
        return DockerShell(context.shell, container, launcher, outputs, variable)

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
        parser = RoverParser(
            prog="rover", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
        )
        parser.add_argument("--dry-run", action="store_true", help="print the commands only")
        subparsers = parser.add_subparsers(dest="command", required=True)
        for name, command in commands.items():
            sub = subparsers.add_parser(
                name, help=command.description, add_help=not command.passthrough
            )
            command.arguments(sub)

        start = next((i for i, word in enumerate(argv) if word in commands), None)
        if start is not None and commands[argv[start]].passthrough:
            args = parser.parse_args(argv[: start + 1])
            args.words, args.extra = argv[start + 1 :], []
            return args
        split = argv.index("--") if "--" in argv else len(argv)
        args, rest = parser.parse_known_args(argv[:split])
        # `test sim --report <package>`: argparse leaves names that follow an option
        trailing = commands[args.command].trailing
        if rest and (not trailing or any(word.startswith("-") for word in rest)):
            parser.error(f"unrecognized arguments: {' '.join(rest)}")
        if rest:
            getattr(args, trailing).extend(rest)
        args.extra = argv[split + 1 :]
        return args


def main(repo) -> int:
    try:
        return App(repo).run(sys.argv[1:])
    except SettingsError as error:
        sys.exit(str(error))
    except KeyboardInterrupt:
        return 130
    except SystemExit as stop:
        if not isinstance(stop.code, str) or not ErrorReport.wanted():
            raise
        ErrorReport().message(stop.code)
        return 1
