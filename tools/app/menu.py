"""The menu of `rover` alone on a terminal: the status on top, the commands below.

Example:
    >>> Menu(index, App(repo).run, KeyReader()).run()  # doctest: +SKIP
"""

import shlex
import sys
from dataclasses import dataclass

from rich.console import Console
from rich.panel import Panel
from rich.prompt import Prompt
from rich.text import Text

from commands.base import WORD

from .rich_output import RichOutput

UP_KEY, DOWN_KEY, ENTER, QUIT = "up", "down", "enter", "quit"


class KeyReader:
    """Reads one key from a posix terminal: up, down, enter, quit, or the character."""

    ARROWS = {"A": UP_KEY, "B": DOWN_KEY}
    PLAIN = {"\r": ENTER, "\n": ENTER, "q": QUIT, "k": UP_KEY, "j": DOWN_KEY}

    def read(self) -> str:
        import select
        import termios
        import tty

        fd = sys.stdin.fileno()
        saved = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            key = sys.stdin.read(1)
            if key == "\x1b":
                waiting = select.select([sys.stdin], [], [], 0.05)[0]
                rest = sys.stdin.read(2) if waiting else ""
                return self.ARROWS.get(rest[-1:], QUIT) if rest[:1] == "[" else QUIT
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        if key == "\x03":
            raise KeyboardInterrupt
        return self.PLAIN.get(key, key)


@dataclass(frozen=True)
class Action:
    """One row of the menu."""

    group: str
    usage: str
    description: str

    @property
    def words(self) -> list:
        """The fixed words that start the usage: `bag record|play ...` gives ["bag"]."""
        found = []
        for word in self.usage.split():
            if "|" in word or not WORD.fullmatch(word):
                break
            found.append(word)
        return found


class Menu:
    """Pick a command with the arrow keys or its number, give its arguments, run it.

    status() returns (title, [LevelRow, ...]) or None. runner(words) runs one command and
    returns its exit code. keys has read() like KeyReader.
    """

    def __init__(self, index, runner, keys, console=None, status=lambda: None):
        self._runner, self._keys, self._status = runner, keys, status
        self._console = console or Console()
        self._actions = [
            Action(group, usage, description)
            for group, rows in index.groups()
            for usage, description in rows
        ]
        self._at = 0
        self._digits = ""

    def run(self) -> int:
        """Show the menu until a command is chosen, run it, return its exit code."""
        while True:
            self._draw()
            key = self._keys.read()
            if key == QUIT:
                return 0
            if self._press(key):
                return self._execute(self._actions[self._at])

    def _press(self, key) -> bool:
        """Move the cursor for one key. True when a command is chosen."""
        count = len(self._actions)
        if key in (UP_KEY, DOWN_KEY):
            self._at = (self._at + (1 if key == DOWN_KEY else -1)) % count
            self._digits = ""
        elif key == ENTER:
            return True
        elif key.isdigit():
            self._digits += key
            number = int(self._digits)
            if 1 <= number <= count:
                self._at = number - 1
                return number * 10 > count
            self._digits = ""
        return False

    def _execute(self, action) -> int:
        self._console.print(Text(f"usage: rover {action.usage}", style="dim"))
        base = " ".join(action.words)
        answer = Prompt.ask(f"rover {base}", default="", show_default=False, console=self._console)
        return self._runner([*action.words, *shlex.split(answer)])

    def _draw(self):
        self._console.clear()
        status = self._status()
        if status is not None:
            title, rows = status
            RichOutput(self._console).tree(title, rows)
        group = ""
        lines = Text()
        for number, action in enumerate(self._actions, start=1):
            if action.group != group:
                group = action.group
                lines.append(f"\n{group}\n", style="bold")
            chosen = number - 1 == self._at
            lines.append(f" {number:>2} {action.usage:<36}", style="reverse" if chosen else "")
            lines.append(f" {action.description}\n", style="reverse dim" if chosen else "dim")
        self._console.print(Panel(lines, title="rover", title_align="left"))
        self._console.print(Text("up/down move, Enter runs, a number jumps, q quits", style="dim"))
