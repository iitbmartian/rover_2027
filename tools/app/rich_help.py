"""`rover help` on rich: the commands by what a person wants to do, one line each.

The index stacks a form over its examples; `rover help <command>` is one panel with the usage, the
arguments, the examples and related commands. Text is never read as markup, so [brackets] stay.

Example:
    >>> RichHelp(index).index()
    rover · main · laptop · ROS domain 10
"""

import argparse

from rich import box
from rich.console import Group
from rich.padding import Padding
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

from .help_layout import HelpLayout
from .theme import Theme

INDENT = 2
USAGE_WIDTH = 50  # the widest the usage column gets on a wide terminal
HINTS = (
    ("rover <command> --help", "every option of one command"),
    ("rover", "the panel: the whole rover in one terminal screen"),
    ("rover --dry-run <command>", "print what would run, change nothing"),
)


class RichHelp:
    """The index and the page of one command. console is injectable for tests."""

    def __init__(self, index, console=None, header=None):
        self._index = index
        self._console = console or Theme.console()
        self._header = header
        self._layout = HelpLayout(index)

    def index(self):
        console = self._console
        if self._header is not None:
            console.print(self._header)
        groups = self._layout.groups()
        rows = [row for group in groups for row in group.rows]
        room = min(USAGE_WIDTH, self._console.width // 2)
        width = max(len(row.usage) for row in rows if len(row.usage) <= room)
        for group in groups:
            console.print()
            console.print(Text(group.title, Theme.DIM if group.older else Theme.TITLE))
            for row in group.rows:
                console.print(self._row(row, width))
        console.print()
        console.print(self._footer())

    def _row(self, row, width):
        """One form: usage and description, its first example on its own line below."""
        usage = Theme.usage(row.usage)
        said = Text(row.summary, Theme.DIM if row.older else "")
        if row.older:
            said = Text("use ", Theme.DIM).append(row.replaced_by, "dim cyan")
            usage.stylize(Theme.DIM)
        stacked = Theme.narrow(self._console) or len(row.usage) > width
        if stacked:
            parts = [Padding(usage, (0, 0, 0, INDENT)), Padding(said, (0, 0, 0, INDENT * 2))]
        else:
            grid = Table.grid(padding=(0, 2))
            grid.add_column(width=width)
            grid.add_column(ratio=1)
            grid.add_row(usage, said)
            parts = [Padding(grid, (0, 0, 0, INDENT))]
        if row.examples and not row.older:
            indent = INDENT * (2 if stacked else 1)
            parts.append(Padding(Theme.example(row.examples[0]), (0, 0, 0, indent)))
        return Group(*parts)

    def _footer(self):
        grid = Table.grid(padding=(0, 2))
        grid.add_column(no_wrap=True)
        grid.add_column()
        for command, what in HINTS:
            grid.add_row(Theme.usage(command, bold=False), Text(what, Theme.DIM))
        return Padding(grid, (0, 0, 0, INDENT))

    def command(self, command):
        parts = []
        for form in command.entries:
            parts.append(Theme.usage(f"rover {form.usage}"))
            parts.append(Text(form.description))
            parts += [Theme.example(line) for line in form.examples]
            parts.append(Text(""))
        arguments = ArgumentTable(command).render()
        if arguments is not None:
            parts += [Text("Arguments", Theme.TITLE), arguments, Text("")]
        if command.see_also:
            see = Text("see also  ", Theme.DIM)
            for number, name in enumerate(command.see_also):
                see.append(", " if number else "")
                see.append(f"rover {name}", Theme.WORD)
            parts.append(see)
        else:
            parts.pop()  # the blank line after the last form
        title = Text(f"rover {command.name}", Theme.NAME)
        panel = Panel(
            Group(*parts), title=title, title_align="left", box=box.ROUNDED, border_style="cyan"
        )
        if self._header is not None:
            self._console.print(self._header)
        self._console.print(panel)


class ArgumentTable:
    """The arguments of a command as a table: name, what it does, default. Built from argparse."""

    EMPTY = (None, False, "", [], (), argparse.SUPPRESS)

    def __init__(self, command):
        self._command = command

    def render(self):
        """The Table, or None when the command has no arguments to explain."""
        parser = argparse.ArgumentParser(prog=f"rover {self._command.name}", add_help=False)
        self._command.documented(parser)
        actions = [a for a in parser._actions if not isinstance(a, argparse._HelpAction)]
        if not actions:
            return None
        table = Table(box=None, padding=(0, 2), pad_edge=False, show_edge=False, expand=True)
        table.add_column("name", style=Theme.OPTION, no_wrap=True)
        table.add_column("what it does", ratio=1)
        table.add_column("default", style=Theme.DIM, no_wrap=True)
        for action in actions:
            table.add_row(self._name(action), self._what(action), self._default(action))
        return table

    @staticmethod
    def _name(action) -> Text:
        if not action.option_strings:
            name = action.metavar or action.dest
            more = " ..." if action.nargs in ("*", "+") else ""
            return Text(f"<{name}>{more}", Theme.PLACEHOLDER)
        text = Text(", ".join(action.option_strings), Theme.OPTION)
        if action.nargs == 0:
            return text
        if action.choices:
            value = "|".join(map(str, action.choices))
            text.append(f" [{value}]" if action.nargs == "?" else f" <{value}>", Theme.PLACEHOLDER)
        else:
            text.append(f" <{action.metavar or action.dest}>", Theme.PLACEHOLDER)
        return text

    @staticmethod
    def _what(action) -> Text:
        said = action.help if action.help not in (None, argparse.SUPPRESS) else ""
        if action.choices and not action.option_strings:
            said = f"{said} ({' | '.join(map(str, action.choices))})".strip()
        return Text(said)

    def _default(self, action) -> Text:
        if isinstance(action, argparse._StoreTrueAction):
            return Text("off")
        if action.default in self.EMPTY:
            return Text("none" if action.nargs in ("*", "+") else "-")
        return Text(str(action.default))
