"""Mistakes in the command line, shown as the same red panel as every other error.

A terminal with rich gets the panel on stderr; a pipe or CI keeps the plain argparse message.
rich is imported only when a panel is drawn: `rover setup` installs it, so rover starts without.
An unknown command comes with the nearest names ("did you mean").

Example:
    >>> ErrorReport(console).unknown("bild", ["build", "test"])
    ╭─ ✗ unknown command: bild ────────╮
    │ did you mean: rover build        │
    ╰──────────────────────────────────╯
"""

import argparse
import re
import sys

from .output import rich_wanted

CHOICES = re.compile(r"invalid choice: '([^']*)' \(choose from (.*)\)")
FIX = re.compile(r"(?:`(rover [^`]+)`|: (rover [\w <>|.=-]+)$)")


class ErrorReport:
    """Prints errors that are not the work of a process: a bad word, a missing argument."""

    def __init__(self, console=None):
        if console is None:
            from .theme import Theme

            console = Theme.console(stderr=True)
        self._console = console

    @staticmethod
    def wanted() -> bool:
        return rich_wanted() and sys.stderr.isatty()

    def show(self, title, lines=(), fix=""):
        from .rich_error import ErrorPanel

        self._console.print(ErrorPanel(title, lines, fix).render(self._console.width))

    @staticmethod
    def _nearest(word, names) -> str:
        from .rich_error import Suggestion

        return Suggestion.of(word, names)

    def unknown(self, word, names, fix="rover help"):
        """An unknown command or choice, with the nearest name."""
        near = self._nearest(word, names)
        lines = [f"did you mean: rover {near}" if near else "they are: " + ", ".join(names)]
        self.show(f"unknown command: {word}", lines, fix)

    def argument(self, parser, message):
        """What argparse reports for `parser`, as a panel."""
        found = CHOICES.search(message)
        command = parser.prog.split()[1] if " " in parser.prog else ""
        if found and not command:
            names = re.findall(r"'([^']*)'", found.group(2))
            return self.unknown(found.group(1), names)
        usage = parser.format_usage().replace("usage: ", "").strip()
        lines = [f"usage: {' '.join(usage.split())}"]
        if found:
            near = self._nearest(found.group(1), re.findall(r"'([^']*)'", found.group(2)))
            lines.insert(0, f"did you mean: {near}" if near else "")
        fix = f"rover help {command}" if command else "rover help"
        self.show(message, [line for line in lines if line], fix)

    def message(self, text):
        """The text of a command that ended with sys.exit(text)."""
        head, _, rest = text.partition("\n")
        title, _, more = head.partition(". ")
        found = FIX.search(text)
        fix = (found.group(1) or found.group(2)) if found else ""
        lines = [more, *rest.splitlines()] if more else rest.splitlines()
        if fix and title.endswith(fix):
            title = title.removesuffix(fix).rstrip(": ")
        self.show(title, [line for line in lines if line.strip()], fix)


class RoverParser(argparse.ArgumentParser):
    """argparse that shows its errors as a panel on a terminal with rich."""

    def error(self, message):
        if not ErrorReport.wanted():
            super().error(message)
        ErrorReport().argument(self, message)
        sys.exit(2)
