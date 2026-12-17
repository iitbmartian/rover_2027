"""The menu of `rover` alone on a terminal: the status on top, the commands below.

Arrow keys move, Enter runs, a number jumps, `/` filters by typing, q quits. The highlighted
action shows its description and examples at the bottom.

Example:
    >>> Menu(index, App(repo).run, KeyReader()).run()  # doctest: +SKIP
"""

import shlex
import sys
from dataclasses import dataclass

from rich.console import Group
from rich.live import Live
from rich.prompt import Prompt
from rich.text import Text

from .help_layout import HelpLayout
from .rich_status import StatusTable
from .theme import Theme

UP_KEY, DOWN_KEY, ENTER, QUIT = "up", "down", "enter", "quit"
BACKSPACE, ESCAPE, FILTER = "backspace", "escape", "/"
HINT = "↑↓ move · Enter run · / filter · q quit"
HINT_FILTER = "type to filter · ↑↓ move · Enter run · Esc clear"
SMALLEST_LIST = 5  # rows of the list kept on a short terminal


class KeyReader:
    """Reads one key from a posix terminal: up, down, enter, quit, escape, or the character.

    It reads bytes from the file descriptor itself: Python's text buffer would take the whole
    arrow sequence (Esc [ A) at once and leave nothing for the wait, so an arrow read as Esc.
    """

    ARROWS = {"A": UP_KEY, "B": DOWN_KEY}
    PLAIN = {"\r": ENTER, "\n": ENTER, "\x7f": BACKSPACE, "\x08": BACKSPACE}

    def __init__(self, fd=None):
        self._fd = sys.stdin.fileno() if fd is None else fd

    def read(self) -> str:
        import termios
        import tty

        saved = termios.tcgetattr(self._fd)
        try:
            tty.setraw(self._fd, termios.TCSANOW)  # TCSAFLUSH would drop keys typed ahead
            key = self._byte()
            if key == "\x1b":
                return self._escape()
        finally:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, saved)
        if key == "\x03":
            raise KeyboardInterrupt
        return self.PLAIN.get(key, key)

    def _byte(self, wait=None) -> str:
        """One byte as a character, or "" when none comes within wait seconds."""
        import os
        import select

        if wait is not None and not select.select([self._fd], [], [], wait)[0]:
            return ""
        return os.read(self._fd, 1).decode("utf-8", "replace")

    def _escape(self) -> str:
        """An arrow (Esc [ A, or Esc O A in application mode) or Esc alone."""
        if self._byte(0.05) not in ("[", "O"):
            return ESCAPE
        return self.ARROWS.get(self._byte(0.05), ESCAPE)


@dataclass(frozen=True)
class Action:
    """One row of the menu."""

    group: str
    usage: str
    description: str
    words: tuple
    examples: tuple = ()
    older: bool = False

    def matches(self, text) -> bool:
        words = text.lower().split()
        found = f"{self.usage} {self.description}".lower()
        return all(word in found for word in words)


class Menu:
    """Pick a command with the arrow keys or its number, give its arguments, run it.

    status() returns (title, [LevelRow, ...]) or None. runner(words) runs one command and
    returns its exit code. keys has read() like KeyReader, so a test gives a fake.
    """

    def __init__(self, index, runner, keys, console=None, status=lambda: None, header=None):
        self._runner, self._keys, self._status = runner, keys, status
        self._console = console or Theme.console()
        self._header = header
        self._actions = [
            Action(
                group.title,
                row.usage,
                row.summary,
                tuple(row.words),
                row.examples,
                row.older,
            )
            for group in HelpLayout(index).groups()
            for row in group.rows
        ]
        self._at = 0
        self._digits = ""
        self._filter = ""
        self._typing = False
        self._shown = None  # (title, rows) of the status, read once

    @property
    def visible(self) -> list:
        """The actions that match the filter."""
        return [a for a in self._actions if a.matches(self._filter)]

    @property
    def chosen(self):
        found = self.visible
        return found[min(self._at, len(found) - 1)] if found else None

    def run(self) -> int:
        """Show the menu until a command is chosen, run it, return its exit code."""
        with self._console.status("reading the graph", spinner="dots"):
            self._shown = self._status()
        with self._screen() as live:
            while True:
                self._draw(live)
                key = self._keys.read()
                if self._quits(key):
                    return 0
                if self._press(key):
                    action = self.chosen
                    break
        return self._execute(action) if action else 0

    def _quits(self, key) -> bool:
        if key == QUIT:
            return True
        if self._typing:
            return False
        return key == "q" or (key == ESCAPE and not self._filter)

    def _screen(self):
        """A full screen on a terminal; elsewhere each frame is printed."""
        return (
            Live(console=self._console, screen=True, auto_refresh=False)
            if (self._console.is_terminal)
            else _Printed(self._console)
        )

    def _draw(self, live):
        live.update(self.render(), refresh=True)

    def _press(self, key) -> bool:
        """Move the cursor or edit the filter for one key. True when a command is chosen."""
        count = len(self.visible)
        if not self._typing:
            key = {"j": DOWN_KEY, "k": UP_KEY}.get(key, key)
        if key in (UP_KEY, DOWN_KEY) and count:
            self._at = (self._at + (1 if key == DOWN_KEY else -1)) % count
            self._digits = ""
        elif key == ENTER:
            return bool(count)
        elif key == ESCAPE:
            self._filter, self._typing, self._at = "", False, 0
        elif self._typing:
            self._edit(key)
        elif key == FILTER:
            self._typing = True
        elif key.isdigit():
            return self._jump(key, count)
        return False

    def _edit(self, key):
        if key == BACKSPACE:
            self._filter = self._filter[:-1]
        elif len(key) == 1 and key.isprintable():
            self._filter += key
        self._at = 0

    def _jump(self, key, count) -> bool:
        self._digits += key
        number = int(self._digits)
        if 1 <= number <= count:
            self._at = number - 1
            return number * 10 > count
        self._digits = ""
        return False

    def _execute(self, action) -> int:
        self._console.print(Text(f"usage: rover {action.usage}", Theme.DIM))
        base = " ".join(action.words)
        answer = Prompt.ask(f"rover {base}", default="", show_default=False, console=self._console)
        return self._runner([*action.words, *shlex.split(answer)])

    # ---- drawing

    def render(self) -> Group:
        """The whole screen: header, status, the list in a window, the detail and the hint."""
        top = self._top()
        bottom = self._bottom()
        used = sum(len(part.plain.splitlines()) or 1 for part in top) + len(bottom) + 2
        room = max(SMALLEST_LIST, self._console.height - used - self._status_lines())
        return Group(*top, self._status_view(), self._list(room), Text(""), *bottom)

    def _top(self) -> list:
        head = self._header if self._header is not None else Text("rover", Theme.NAME)
        return [head, Text("")]

    def _status_lines(self) -> int:
        if self._shown is None or not self._shown[1]:
            return 0
        return len(self._shown[1]) + 5

    def _status_view(self):
        if self._shown is None:
            return Text("")
        _, rows = self._shown
        narrow = Theme.narrow(self._console)
        return Group(StatusTable(rows, narrow=narrow).render(), Text(""))

    def _list(self, room) -> Text:
        """The actions with their group titles, the chosen row in reverse video, in a window of
        `room` lines that keeps the chosen row in view."""
        lines, at_line, group = [], 0, ""
        for number, action in enumerate(self.visible):
            if action.group != group:
                lines += [Text("")] if group else []
                group = action.group
                lines.append(Text(group, Theme.DIM if action.older else Theme.TITLE))
            if number == min(self._at, len(self.visible) - 1):
                at_line = len(lines)
            lines.append(self._line(number, action))
        start = min(max(0, at_line - room // 2), max(0, len(lines) - room))
        text = Text("\n").join(lines[start : start + room])
        if not lines:
            text = Text("nothing matches the filter", Theme.DIM)
        return text

    def _line(self, number, action) -> Text:
        chosen = number == min(self._at, len(self.visible) - 1)
        line = Text(f" {number + 1:>2} ")
        usage = Theme.usage(action.usage, bold=not action.older)
        if action.older:
            usage.stylize(Theme.DIM)
        line.append_text(usage)
        if chosen:
            line.stylize("reverse")
        return line

    def _bottom(self) -> list:
        parts = []
        action = self.chosen
        if action is not None:
            parts.append(Text(action.description, ""))
            parts += [Theme.example(example) for example in action.examples[:2]]
        parts.append(Text(""))
        if self._typing or self._filter:
            parts.append(Text(f"/ {self._filter}", Theme.OPTION))
        parts.append(Text(HINT_FILTER if self._typing else HINT, Theme.DIM))
        return parts


class _Printed:
    """Stands in for Live where the console is not a terminal: each frame is printed."""

    def __init__(self, console):
        self._console = console

    def __enter__(self):
        return self

    def __exit__(self, *_):
        return False

    def update(self, renderable, refresh=False):
        self._console.print(renderable)
