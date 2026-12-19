"""The error panel: one red rounded panel with what failed, why, the fix and the log.

Example:
    >>> console.print(ErrorPanel("boards did not start", ["no answer"], "rover logs boards"))
    ╭─ ✗ boards did not start ─────────╮
    │ no answer                        │
    │                                  │
    │ fix: rover logs boards           │
    ╰──────────────────────────────────╯
"""

import difflib
from pathlib import Path

from rich import box
from rich.console import Group
from rich.panel import Panel
from rich.text import Text

from .theme import Theme

TAIL = 10  # the lines of the log shown


class ErrorPanel:
    """What failed (title), the reasons, the command that fixes it and the log of the process."""

    def __init__(self, title, lines=(), fix="", log=""):
        self._title, self._lines, self._fix, self._log = title, list(lines), fix, log

    def tail(self) -> list:
        """The last lines of the log, when there is one."""
        if not self._log:
            return []
        try:
            text = Path(self._log).read_text(encoding="utf-8", errors="replace")
        except OSError:
            return []
        return [line.strip() for line in text.splitlines() if line.strip()][-TAIL:]

    def render(self, width=80) -> Panel:
        tail = self.tail()
        reasons = [line for line in self._lines if line.strip() not in tail]
        body = [Text(line) for line in reasons]
        if tail:
            body += [Text(f"  {line}", Theme.DIM) for line in tail]
        if self._fix or self._log:
            body.append(Text(""))
        if self._fix:
            body.append(Text("fix: ", Theme.DIM).append(self._fix, Theme.WORD))
        if self._log:
            body.append(Text("log: ", Theme.DIM).append(self._log, Theme.DIM))
        headline = Text(f"✗ {self._title}", "bold red")
        if len(headline.plain) + 6 > width:  # a long title does not fit in the border
            body.insert(0, headline)
            headline = Text("✗", "bold red")
        return Panel(
            Group(*body),
            title=headline,
            title_align="left",
            box=box.ROUNDED,
            border_style="red",
        )


class Suggestion:
    """The command nearest to a word that is not one: `bild` gives `build`."""

    @staticmethod
    def of(word, names) -> str:
        found = difflib.get_close_matches(word, list(names), n=1, cutoff=0.6)
        return found[0] if found else ""
