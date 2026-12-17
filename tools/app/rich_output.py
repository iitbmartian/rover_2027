"""The rich form of Output: the same calls as PlainOutput, with colour for state only.

Green is up or done, yellow partly or starting, red failed, grey down, skipped or waiting.

Example:
    >>> out = RichOutput()
    >>> out.step("boards", DONE, "6 of 6 boards answer", 3.1)
    ✓ boards   6 of 6 boards answer  3.1 s
"""

from contextlib import contextmanager

from rich.console import Console
from rich.live import Live
from rich.panel import Panel
from rich.text import Text
from rich.tree import Tree

from .output import DONE, DOWN, FAILED, PARTLY, SKIPPED, STARTING, UP, WAITING

MARKS = {DONE: "✓", SKIPPED: "·", WAITING: "·", STARTING: "…", FAILED: "✗"}
MARKS |= {UP: "●", PARTLY: "◐", DOWN: "○"}
STYLES = {DONE: "green", UP: "green", PARTLY: "yellow", STARTING: "yellow", FAILED: "red"}
GREY = "grey50"


def style(state) -> str:
    return STYLES.get(state, GREY)


class RichProgress:
    """One line per name, updated in place while the work goes on."""

    def __init__(self, output, names, live):
        self._output, self._live = output, live
        self._lines = {name: output.step_text(name, WAITING) for name in names}
        self._live.update(self._render())

    def set(self, name, state, note="", seconds=None):
        self._lines[name] = self._output.step_text(name, state, note, seconds)
        self._live.update(self._render())

    def _render(self):
        return Text("\n").join(self._lines.values())


class RichOutput:
    """Output on rich. console is injectable for tests."""

    def __init__(self, console=None):
        self.console = console or Console()

    def line(self, text=""):
        self.console.print(Text(text))

    @staticmethod
    def step_text(name, state, note="", seconds=None) -> Text:
        text = Text(f"{MARKS[state]} ", style=style(state))
        text.append(f"{name:<8} ", style=style(state) if state != DONE else "")
        text.append(note)
        if seconds is not None:
            text.append(f"  {seconds:.1f} s", style=GREY)
        return text

    def step(self, name, state, note="", seconds=None):
        """One level or task: started, done, skipped, waiting or failed."""
        self.console.print(self.step_text(name, state, note, seconds))

    @contextmanager
    def progress(self, names):
        """One line per name, updated in place: progress.set(name, state, note)."""
        with Live(console=self.console, refresh_per_second=8) as live:
            yield RichProgress(self, names, live)

    def error(self, title, lines=(), fix="", log=""):
        """What failed, why, and what to do, in one red panel."""
        body = [Text(text) for text in lines]
        if fix:
            body.append(Text(f"check: {fix}"))
        if log:
            body.append(Text(f"log: {log}", style=GREY))
        content = Text("\n").join(body)
        self.console.print(Panel(content, title=Text(f"✗ {title}"), border_style="red"))

    def tree(self, title, rows, verbose=False):
        """The levels as a tree: title, then one row per LevelRow, nodes under it when verbose."""
        root = Tree(Text(title, style="bold"))
        branches = [root]
        for row in rows:
            parent = branches[min(row.depth, len(branches) - 1)]
            branch = parent.add(self._row_text(row))
            del branches[row.depth + 1 :]
            branches.append(branch)
            for node, running in row.nodes if verbose else ():
                mark, colour = ("●", "green") if running else ("○", GREY)
                branch.add(Text(f"{mark} {node}", style=colour))
        self.console.print(root)

    @staticmethod
    def _row_text(row) -> Text:
        colour = style(row.state)
        text = Text(f"{MARKS[row.state]} ", style=colour)
        text.append(f"{row.name:<12}", style="bold")
        text.append(f"  {row.state}", style=colour)
        for part in (row.computer, row.detail, row.since):
            if part:
                text.append(f"  {part}", style=GREY if part == row.since else "")
        return text
