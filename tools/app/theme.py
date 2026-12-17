"""The look of the rover command line: one place for every colour, mark and usage style.

Names are bold cyan, fixed words cyan, <placeholders> italic, options yellow, examples dim with a
"$ " prompt. States: green up or done, yellow partly or starting, red failed, grey the rest.
Nothing here reads markup: all text is placed in Text objects, so [brackets] stay as written.

Example:
    >>> Theme.usage("build [package ...]").plain
    'build [package ...]'
"""

import os
import re
import sys

from rich.console import Console
from rich.text import Text

from .output import DONE, DOWN, FAILED, PARTLY, SKIPPED, STARTING, UP, WAITING

NARROW = 80  # below this the help stacks the usage over its description
MINIMUM = 60  # the narrowest terminal that stays readable


class Theme:
    """Styles, marks and the styled forms of a usage line."""

    NAME, WORD, PLACEHOLDER, OPTION = "bold cyan", "cyan", "italic", "yellow"
    EXAMPLE, DIM, TITLE, ERROR = "dim", "dim", "bold", "red"
    GREY = "grey50"
    MARKS = {DONE: "✓", SKIPPED: "·", WAITING: "·", STARTING: "…", FAILED: "✗"}
    MARKS |= {UP: "●", PARTLY: "◐", DOWN: "○"}
    STYLES = {DONE: "green", UP: "green", PARTLY: "yellow", STARTING: "yellow", FAILED: "red"}
    WORDS = {UP: "up", PARTLY: "partly up", DOWN: "down", WAITING: "waiting"}
    TOKEN = re.compile(
        r"(?P<space>\s+)|(?P<bracket>[\[\]])|(?P<holder><[^<>]*>)|(?P<option>--?[A-Za-z][\w-]*)"
        r"|(?P<word>[^\s\[\]<>]+)"
    )
    FIXED = re.compile(r"[a-z0-9-]+")

    @classmethod
    def style(cls, state) -> str:
        return cls.STYLES.get(state, cls.GREY)

    @classmethod
    def state(cls, state, text="") -> Text:
        """The mark and the word of a state, in its colour."""
        return Text(f"{cls.MARKS[state]} {text or cls.WORDS.get(state, state)}", cls.style(state))

    @classmethod
    def usage(cls, usage, bold=True) -> Text:
        """A usage line in colour: the first word is the command, [ ] and ... stay as written."""
        text, first = Text(no_wrap=False), True
        for found in cls.TOKEN.finditer(usage):
            kind, piece = found.lastgroup, found.group()
            if kind == "space":
                text.append(piece)
            elif kind == "bracket" or piece == "...":
                text.append(piece, cls.DIM)
            elif kind == "holder":
                text.append(piece, cls.PLACEHOLDER)
            elif kind == "option":
                text.append(piece, cls.OPTION)
            else:
                text.append_text(cls._word(piece, first and bold))
            first = False
        return text

    @classmethod
    def _word(cls, piece, name) -> Text:
        if name:
            return Text(piece, cls.NAME)
        choices = piece.split("|")
        if not all(cls.FIXED.fullmatch(c) or c.startswith("-") for c in choices):
            return Text(piece, cls.PLACEHOLDER)
        text = Text()
        for number, choice in enumerate(choices):
            if number:
                text.append("|", cls.DIM)
            text.append(choice, cls.OPTION if choice.startswith("-") else cls.WORD)
        return text

    @classmethod
    def example(cls, command) -> Text:
        """An example line: dim, with the prompt."""
        return Text(f"$ {command}", cls.EXAMPLE)

    @classmethod
    def command(cls, command) -> Text:
        """A command to type, in the colour of a fixed word."""
        return Text(command, cls.WORD)

    @classmethod
    def console(cls, **options) -> Console:
        """A console that keeps to NO_COLOR and to the width of a small terminal."""
        console = Console(**options)
        if os.environ.get("NO_COLOR"):
            console.no_color = True
        return console

    @staticmethod
    def narrow(console) -> bool:
        return console.width < NARROW

    @staticmethod
    def tty() -> bool:
        return sys.stdout.isatty()
