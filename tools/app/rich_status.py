"""The status table: processes with tree guides, their state, computer, detail and since.

Example:
    >>> console.print(StatusTable(rows, verbose=True).render())
"""

from rich.console import Group
from rich.table import Table
from rich.text import Text

from .output import DOWN, PARTLY, UP, WAITING
from .theme import Theme

ORDER = (UP, PARTLY, WAITING, DOWN)
WIDE = ("├── ", "└── ", "│   ", "    ")
SMALL = ("├ ", "└ ", "│ ", "  ")  # for a narrow terminal


class Entry:
    """One line of the table: a process, or a node under it."""

    def __init__(self, depth, row, node="", running=False):
        self.depth, self.row, self.node, self.running = depth, row, node, running


class StatusTable:
    """The rows of `rover status` as a Table, a summary line and a hint for what to do next."""

    def __init__(self, rows, verbose=False, simulator="", narrow=False):
        self._rows, self._verbose, self._simulator = list(rows), verbose, simulator
        self._guides = SMALL if narrow else WIDE
        self._narrow = narrow

    def entries(self) -> list:
        found = []
        for row in self._rows:
            found.append(Entry(row.depth, row))
            for node, running in row.nodes if self._verbose else ():
                found.append(Entry(row.depth + 1, row, node, running))
        return found

    def prefixes(self, entries) -> list:
        """The guide text before each entry: ├── └── and │ for the processes that go on."""
        branch, last, bar, blank = self._guides
        going, found = {}, []
        for number, entry in enumerate(entries):
            more = self._has_sibling_below(entries, number)
            going[entry.depth] = more
            lead = "".join(bar if going.get(depth) else blank for depth in range(entry.depth))
            found.append(lead + (branch if more else last))
        return found

    @staticmethod
    def _has_sibling_below(entries, number) -> bool:
        depth = entries[number].depth
        for later in entries[number + 1 :]:
            if later.depth < depth:
                return False
            if later.depth == depth:
                return True
        return False

    def table(self) -> Table:
        table = Table(box=None, padding=(0, 2), pad_edge=False, header_style=Theme.DIM)
        entries = self.entries()
        cells = [self._cells(e, p) for e, p in zip(entries, self.prefixes(entries), strict=True)]
        heads = ["process", "state", "on" if self._narrow else "computer", "detail", "since"]
        # process, state and computer always; detail and since only when some row has them
        shown = [0, 1, 2] + [c for c in (3, 4) if any(len(r) > c and r[c].plain for r in cells)]
        for column in shown:
            table.add_column(
                heads[column], no_wrap=column != 3, style=Theme.DIM if column == 4 else None
            )
        for row in cells:
            table.add_row(*(row[column] for column in shown))
        return table

    def _cells(self, entry, prefix) -> list:
        row = entry.row
        first = Text(prefix, Theme.DIM)
        if entry.node:
            colour = "green" if entry.running else "red"
            first.append(f"{'●' if entry.running else '○'} {entry.node}", colour)
            word = "running" if entry.running else "missing"
            return self._fill([first, Text(word, colour), Text(""), Text("")])
        first.append(row.name, Theme.TITLE)
        detail = Text(row.detail, Theme.DIM if row.state in (WAITING, DOWN) else "")
        return self._fill([first, Theme.state(row.state), Text(row.computer), detail], row.since)

    def _fill(self, cells, since="") -> list:
        return cells if self._narrow else [*cells, Text(since, Theme.DIM)]

    def counts(self) -> dict:
        return {state: sum(1 for row in self._rows if row.state == state) for state in ORDER}

    def summary(self) -> Text:
        """3 up · 1 partly up · 7 down, each count in the colour of its state."""
        text = Text()
        for state, count in self.counts().items():
            if not count:
                continue
            if text.plain:
                text.append(" · ", Theme.DIM)
            text.append(f"{count} {Theme.WORDS[state]}", Theme.style(state))
        return text

    def next_processes(self) -> list:
        """The processes that are not up and have none below them that is not: starting one starts
        what it needs. A process no computer runs is left out, except in a simulator."""
        found = []
        for number, row in enumerate(self._rows):
            if row.state == UP or not (row.computer or self._simulator):
                continue
            below = self._rows[number + 1 :]
            subtree = []
            for later in below:
                if later.depth <= row.depth:
                    break
                subtree.append(later)
            if all(later.state == UP for later in subtree):
                found.append(row.name)
        return found

    def hint(self):
        names = self.next_processes()
        if not names:
            return None
        sim = f" --sim {self._simulator}" if self._simulator else ""
        command = f"rover up {' '.join(names)}{sim}"
        return Text("start them: ", Theme.DIM).append(command, Theme.WORD)

    def render(self) -> Group:
        parts = [self.table(), Text(""), self.summary()]
        hint = self.hint()
        if hint is not None:
            parts.append(hint)
        return Group(*parts)
