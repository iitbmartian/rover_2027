"""What the Run screen works on, without a terminal: the tree of processes and their nodes, the
tail of a log file and the filter. Plain classes, tested on their own."""

from collections import deque
from dataclasses import dataclass
from pathlib import Path

FIRST = 65536  # bytes read from the end of a log that is opened
KEEP = 2000  # lines kept of a log


@dataclass(frozen=True)
class TreeRow:
    """One line of the tree: a process, or one of its nodes (node is "" for a process)."""

    key: str
    process_key: str
    process: object  # the ProcessView
    node: str = ""
    running: bool = False
    folded: bool = False  # a process row only: its nodes are hidden


class RunTree:
    """The rows of the tree. The selected process shows its nodes; Enter flips that for a process.

    Example:
        >>> tree = RunTree()
        >>> [r.key for r in tree.rows(processes, "boards@pi")]
        ['L|can@pi', 'L|boards@pi', 'N|boards@pi|fl_board', ...]
    """

    def __init__(self):
        self._flipped = set()

    @staticmethod
    def process_key(process) -> str:
        return f"{process.name}@{process.computer}"

    def flip(self, process_key):
        self._flipped ^= {process_key}

    def rows(self, processes, selected) -> tuple:
        rows = []
        for process in processes:
            key = self.process_key(process)
            shown = (key == selected) != (key in self._flipped)
            rows.append(TreeRow(f"L|{key}", key, process, folded=bool(process.nodes) and not shown))
            if shown:
                rows.extend(
                    TreeRow(f"N|{key}|{name}", key, process, name, running)
                    for name, running in process.nodes
                )
        return tuple(rows)


@dataclass(frozen=True)
class LogChange:
    """What a look at the file found: the old lines are gone (reset), and these lines are new."""

    reset: bool = False
    lines: tuple = ()


class LogTail:
    """The last lines of one log file, and the lines that come after. A file that shrank (it was
    truncated or replaced) is read again from its start.

    Example:
        >>> tail = LogTail()
        >>> tail.open(Path("boards.log"))
        >>> tail.poll().lines
        ('[INFO] boards up',)
    """

    def __init__(self):
        self.path = None
        self._offset = 0
        self._partial = ""
        self._fresh = True

    def open(self, path):
        """Follow another file (or none, with None). The next poll() reports a reset."""
        self.path = Path(path) if path else None
        self._offset, self._partial = 0, ""
        self._fresh = True

    def poll(self) -> LogChange:
        reset, self._fresh = self._fresh, False
        if self.path is None:
            return LogChange(reset)
        try:
            size = self.path.stat().st_size
        except OSError:
            return LogChange(reset)
        if size < self._offset:  # truncated
            self._offset, self._partial, reset = 0, "", True
        begin = self._offset
        middle = reset and size > FIRST  # a big file: only its end, from the next full line
        if middle:
            begin = size - FIRST
        if size == begin:
            return LogChange(reset)
        text = self._read(begin, size)
        self._offset = size
        if middle:
            text = text.partition("\n")[2]
        pieces = (self._partial + text).split("\n")
        self._partial = pieces.pop()
        return LogChange(reset, tuple(p.rstrip("\r") for p in pieces))

    def _read(self, start, size) -> str:
        try:
            with open(self.path, "rb") as handle:
                handle.seek(start)
                return handle.read(size - start).decode("utf-8", "replace")
        except OSError:
            return ""


class LogLines:
    """The lines of the log kept, and the filter that picks the ones to show.

    Example:
        >>> lines = LogLines()
        >>> lines.apply(LogChange(True, ("a ok", "b ERROR")))
        >>> lines.set_filter("error"); lines.shown()
        ['b ERROR']
    """

    def __init__(self):
        self._all = deque(maxlen=KEEP)
        self.text = ""

    def apply(self, change) -> list:
        """Take a change; give the new lines that pass the filter."""
        if change.reset:
            self._all.clear()
        self._all.extend(change.lines)
        return [line for line in change.lines if self.matches(line)]

    def set_filter(self, text):
        self.text = text.strip()

    def matches(self, line) -> bool:
        return self.text.lower() in line.lower()

    def shown(self) -> list:
        return [line for line in self._all if self.matches(line)]

    @property
    def total(self) -> int:
        return len(self._all)


class LogPlace:
    """Where the log of a process can be read: here, or on the computer that runs it."""

    @staticmethod
    def elsewhere(process, this) -> bool:
        places = [p for p in process.computer.split(",") if p]
        return bool(this and places and this not in places)

    @staticmethod
    def note(process) -> str:
        return f"log on {process.computer}: rover logs {process.name}"
