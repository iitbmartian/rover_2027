"""`rover help` on rich: one panel per group, one row per command form, the examples dimmed."""

import argparse

from rich.console import Console, Group
from rich.panel import Panel
from rich.table import Table
from rich.text import Text


class RichHelp:
    """The index and the page of one command. console is injectable for tests."""

    def __init__(self, index, console=None):
        self._index = index
        self._console = console or Console()

    def index(self):
        self._console.print(Text("usage: rover [--dry-run] <command> [arguments]", style="bold"))
        for group, commands in self._index.members():
            self._console.print(Panel(self._rows(commands), title=group, title_align="left"))
        note = "--dry-run prints what would run. `rover help <command>` explains one."
        self._console.print(Text(note, style="dim"))

    def command(self, command):
        parts = [self._rows([command], prefix="rover ")]
        if not command.passthrough:
            parser = argparse.ArgumentParser(prog=f"rover {command.name}")
            command.arguments(parser)
            parts += [Text(""), Text(parser.format_help())]
        self._console.print(Panel(Group(*parts), title=f"rover {command.name}", title_align="left"))

    @staticmethod
    def _rows(commands, prefix="") -> Table:
        table = Table.grid(padding=(0, 2))
        table.add_column(style="bold", no_wrap=True)
        table.add_column()
        for command in commands:
            for usage, description in command.forms:
                table.add_row(prefix + usage, description)
            for example in command.examples:
                table.add_row("", Text(f"e.g. {example}", style="dim"))
        return table
