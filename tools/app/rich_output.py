"""The rich form of Output: the same calls as PlainOutput, laid out with rich.

Green is up or done, yellow partly or starting, red failed, grey down, skipped or waiting. Text is
always placed in Text objects, so [brackets] in a message are never read as markup.

Example:
    >>> out = RichOutput()
    >>> out.step("boards", DONE, "6 of 6 boards answer", 3.1)
    ✓ boards   6 of 6 boards answer  3.1 s
"""

import time
from contextlib import contextmanager

from rich.console import Group
from rich.live import Live
from rich.spinner import Spinner
from rich.table import Table
from rich.text import Text

from .output import DONE, STARTING, WAITING
from .rich_error import ErrorPanel
from .rich_status import StatusTable
from .theme import Theme


class Entry:
    """What one row of the progress table shows."""

    def __init__(self, state=WAITING):
        self.state, self.note, self.seconds = state, "", None
        self.began = time.monotonic()
        self.commands = []


class ProgressTable:
    """One row per process: a spinner while it starts, then a mark, a note and the seconds.

    It is drawn again on each refresh, so the seconds of a process that starts keep counting.
    """

    def __init__(self, names, clock=time.monotonic):
        self._clock = clock
        self._entries = {name: Entry() for name in names}

    def set(self, name, state, note="", seconds=None):
        entry = self._entries.setdefault(name, Entry())
        if state == STARTING and entry.state != STARTING:
            entry.began = self._clock()
        entry.state, entry.note, entry.seconds = state, note, seconds

    def command(self, name, text):
        self._entries.setdefault(name, Entry()).commands.append(text)

    def __rich_console__(self, console, options):
        table = Table.grid(padding=(0, 2))
        table.add_column(width=1)
        table.add_column(no_wrap=True)
        table.add_column(ratio=1)
        table.add_column(justify="right", no_wrap=True)
        for name, entry in self._entries.items():
            mark = self._mark(entry)
            style = Theme.style(entry.state) if entry.state != DONE else ""
            took = self._seconds(entry)
            table.add_row(mark, Text(name, style or Theme.TITLE), Text(entry.note), took)
            for command in entry.commands:
                table.add_row("", "", Theme.example(command), "")
        yield table

    @staticmethod
    def _mark(entry):
        if entry.state == STARTING:
            return Spinner("dots", style=Theme.style(STARTING))
        return Text(Theme.MARKS[entry.state], Theme.style(entry.state))

    def _seconds(self, entry) -> Text:
        if entry.seconds is not None:
            return Text(f"{entry.seconds:.1f} s", Theme.DIM)
        if entry.state == STARTING:
            return Text(f"{self._clock() - entry.began:.1f} s", Theme.DIM)
        return Text("")


class RichProgress:
    """What `progress(names)` hands out: set(), and command() for what a dry run would run."""

    def __init__(self, table, live):
        self._table, self._live = table, live

    def set(self, name, state, note="", seconds=None):
        self._table.set(name, state, note, seconds)
        self._live.refresh()

    def command(self, name, text) -> bool:
        """Shown dim under its process. True: the caller need not print it."""
        self._table.command(name, text)
        self._live.refresh()
        return True


class RichOutput:
    """Output on rich. console is injectable for tests; header is the line above a status."""

    dry_run = False
    rich = True

    def __init__(self, console=None, header=None):
        self.console = console or Theme.console()
        self.header = header
        self._live = None

    def line(self, text=""):
        self.console.print(Text(text))

    @staticmethod
    def step_text(name, state, note="", seconds=None) -> Text:
        text = Text(f"{Theme.MARKS[state]} ", style=Theme.style(state))
        text.append(f"{name:<8} ", style=Theme.style(state) if state != DONE else "")
        text.append(note)
        if seconds is not None:
            text.append(f"  {seconds:.1f} s", style=Theme.DIM)
        return text

    def step(self, name, state, note="", seconds=None):
        """One process or task: started, done, skipped, waiting or failed."""
        self.console.print(self.step_text(name, state, note, seconds))

    @contextmanager
    def progress(self, names):
        """One row per name, updated in place: progress.set(name, state, note)."""
        table = ProgressTable(names)
        with Live(table, console=self.console, refresh_per_second=10) as live:
            yield RichProgress(table, live)

    def result(self, ok, text):
        """The last line of up, down and restart: what happened, in one line."""
        if self.dry_run:
            self.console.print(Text("· dry run: nothing was started or stopped", Theme.DIM))
            return
        mark = "✓" if ok else "✗"
        self.console.print(Text(f"{mark} {text}", "green" if ok else "red"))

    def error(self, title, lines=(), fix="", log=""):
        """What failed, why, and what to do, in one red panel."""
        panel = ErrorPanel(title, lines, fix, log)
        self.console.print(panel.render(self.console.width))

    def tree(self, title, rows, verbose=False, simulator=""):
        """The processes as a table with tree guides, a summary and the next command."""
        table = StatusTable(rows, verbose, simulator, Theme.narrow(self.console))
        head = self.header if self.header is not None else Text(title, Theme.TITLE)
        parts = [head, Text(""), table.render()]
        if self._live is None:
            self.console.print(Group(*parts))
            return
        stamp = time.strftime("%H:%M:%S")
        parts.append(Text(f"updated {stamp} · Ctrl+C to stop", Theme.DIM))
        self._live.update(Group(*parts), refresh=True)

    @contextmanager
    def watching(self, active=True):
        """Draw each tree in the same place instead of below the last one."""
        if not active:
            yield
            return
        with Live(console=self.console, auto_refresh=False, transient=False) as live:
            self._live = live
            try:
                yield
            finally:
                self._live = None

    def again(self):
        """Between two looks of --watch. The plain form prints a blank line here."""
