"""What the rover commands print: steps, the process tree, errors and plain lines.

Every command prints through Output, so all of them look the same. This is the plain form, for
CI, Windows and a pipe. A form on `rich` takes the same calls.

Example:
    >>> out = PlainOutput()
    >>> out.step("boards", DONE, "6 of 6 boards answer", 3.1)
     ok  boards   6 of 6 boards answer  3.1 s
"""

import sys
from contextlib import contextmanager
from dataclasses import dataclass, field

# the states of a step and of a process; each form gives each its own mark and colour
DONE, SKIPPED, STARTING, WAITING, FAILED = "done", "skipped", "starting", "waiting", "failed"
UP, PARTLY, DOWN = "up", "partly", "down"


@dataclass(frozen=True)
class ProcessRow:
    """One line of the status tree."""

    name: str
    depth: int  # 0 for a process that needs nothing, +1 below the process it needs
    state: str  # UP, PARTLY, WAITING or DOWN
    computer: str = ""
    detail: str = ""  # "6 of 6", "swerve_kinematics missing", "waits for loops"
    since: str = ""  # "12 min"
    nodes: tuple = field(default=())  # (name, running) pairs, shown with verbose


class PlainProgress:
    """The plain form of progress: each change is printed as a step."""

    def __init__(self, output):
        self._output = output

    def set(self, name, state, note="", seconds=None):
        self._output.step(name, state, note, seconds)

    def command(self, name, text) -> bool:
        """False: the caller prints the command, as a dry run always did."""
        return False


class PlainOutput:
    """Plain lines, no colour."""

    dry_run = False
    header = None
    rich = False
    MARKS = {DONE: "ok", SKIPPED: "--", STARTING: "..", WAITING: " .", FAILED: "!!"}
    MARKS |= {UP: "up", PARTLY: "~~", DOWN: "  "}

    def line(self, text=""):
        print(text)

    def step(self, name, state, note="", seconds=None):
        """One process or task: started, done, skipped, waiting or failed."""
        took = f"  {seconds:.1f} s" if seconds is not None else ""
        print(f" {self.MARKS[state]}  {name:<8} {note}{took}".rstrip())

    @contextmanager
    def progress(self, names):
        """One entry per name while `rover up` works: progress.set(name, state, note)."""
        yield PlainProgress(self)

    def error(self, title, lines=(), fix="", log=""):
        """What failed, why, and what to do."""
        print(f"error: {title}")
        for text in lines:
            print(f"  {text}")
        if fix:
            print(f"  fix: {fix}")
        if log:
            print(f"  log: {log}")

    def result(self, ok, text):
        """The last line of up and down. The plain form has none: the steps said it."""

    @contextmanager
    def watching(self, active=True):
        """The plain form of --watch prints each look below the last."""
        yield

    def again(self):
        print()

    def tree(self, title, rows, verbose=False, simulator=""):
        """The processes as a tree: title, then one line per ProcessRow."""
        print(title)
        for row in rows:
            parts = [row.state, row.computer, row.detail, row.since]
            text = "  ".join(p for p in parts if p)
            print(f"{'  ' * row.depth}{self.MARKS[row.state]} {row.name:<14} {text}".rstrip())
            for node, running in row.nodes if verbose else ():
                print(f"{'  ' * (row.depth + 2)}{'up' if running else '--'} {node}")


def rich_wanted(plain=False):
    """True on a terminal with rich installed, unless plain is asked for."""
    if plain or not sys.stdout.isatty():
        return False
    try:
        import rich  # noqa: F401
    except ImportError:
        return False
    return True


def make_output(plain=False):
    """The rich form on a terminal with rich installed, the plain form otherwise."""
    if not rich_wanted(plain):
        return PlainOutput()
    from app.rich_output import RichOutput

    return RichOutput()
