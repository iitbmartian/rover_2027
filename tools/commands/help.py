"""rover help: the index of commands, or one command."""

import argparse
import sys

from app.errors import ErrorReport
from app.output import rich_wanted

from .base import Command


class HelpCommand(Command):
    name = "help"
    group = "Help"
    usage = "help [command]"
    description = "every command, or the arguments of one; `rover` alone lists them too"
    on_host = True
    summary = "every command, or one in detail"
    form_examples = {usage: ("rover help up",)}

    def __init__(self, context, index):
        super().__init__(context)
        self._index = index

    @property
    def completions(self) -> list:
        return list(self._index.commands)

    def arguments(self, parser):
        parser.add_argument("topic", nargs="?", help="a command")

    def run(self, args) -> int:
        rich = None
        if rich_wanted():
            from app.header import Header
            from app.rich_help import RichHelp

            header = Header(self._context.repo, self._context.settings.processes).text()
            rich = RichHelp(self._index, header=header)
        if not args.topic:
            if rich is None:
                print(self._index.text())
            else:
                rich.index()
            return 0
        command = self._index.commands.get(args.topic)
        if command is None and rich is not None:
            from app.theme import Theme

            ErrorReport(Theme.console()).unknown(args.topic, list(self._index.commands))
            return 1
        if command is None:
            sys.exit(f"unknown command: {args.topic}. `rover help` lists them")
        if rich is None:
            self._explain(command)
        else:
            rich.command(command)
        return 0

    @staticmethod
    def _explain(command):
        for usage, description in command.forms:
            print(f"rover {usage}\n    {description}")
        if command.passthrough:
            return
        parser = argparse.ArgumentParser(prog=f"rover {command.name}")
        command.arguments(parser)
        print()
        parser.print_help()
