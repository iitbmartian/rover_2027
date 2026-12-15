"""rover help: the index of commands, or one command."""

import argparse
import sys

from .base import Command


class HelpCommand(Command):
    name = "help"
    group = "Help"
    usage = "help [command]"
    description = "every command, or the arguments of one; `rover` alone lists them too"
    on_host = True

    def __init__(self, context, index):
        super().__init__(context)
        self._index = index

    @property
    def completions(self) -> list:
        return list(self._index.commands)

    def arguments(self, parser):
        parser.add_argument("topic", nargs="?", help="a command")

    def run(self, args) -> int:
        if not args.topic:
            print(self._index.text())
            return 0
        command = self._index.commands.get(args.topic)
        if command is None:
            sys.exit(f"unknown command: {args.topic}. `rover help` lists them")
        self._explain(command)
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
