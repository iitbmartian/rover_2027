"""What every command receives and offers."""

import argparse
import inspect
import re
from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path

from app.settings import Settings
from shell.host import Shell
from shell.ros import RosShell

WORD = re.compile(r"[a-z0-9-]+(\|[a-z0-9-]+)*")  # a fixed word of a usage, or choices: start|stop


@dataclass(frozen=True)
class Form:
    """One row of the index: what to type, what it does, and how it looks in the rich help.

    summary is the short description of the rich view, description stays for the plain help.
    """

    usage: str
    description: str
    summary: str = ""
    examples: tuple = ()

    @property
    def short(self) -> str:
        return self.summary or self.description


@dataclass(frozen=True)
class Context:
    repo: Path
    settings: Settings
    shell: Shell
    ros: RosShell
    python: str  # interpreter that runs the repository's scripts

    def path(self, name) -> Path:
        """The entry of settings.paths, as a path in this checkout."""
        return self.repo / getattr(self.settings.paths, name)


class Command(ABC):
    """One rover command.

    The index and the help are built from group, usage and description.
    A passthrough command takes the words after its name as they are, in args.words.
    An on_host command runs on this machine on Windows too.
    """

    name = ""
    group = ""
    usage = ""  # the words after `rover`, the name alone when empty
    description = ""
    passthrough = False
    on_host = False
    trailing = ""  # the list argument that also takes the words after an option
    summary = ""  # a shorter description for the rich view, of a command with one form
    summaries: dict = {}  # the same for a command with several forms, by usage
    form_examples: dict = {}  # the examples of each form, by usage
    see_also: tuple = ()  # names of related commands, for `rover help <command>`

    def __init__(self, context: Context):
        self._context = context

    @property
    def forms(self) -> tuple:
        """(usage, description) of each row the command has in the index."""
        return ((self.usage or self.name, self.description),)

    @property
    def entries(self) -> tuple:
        """The Form of each row, each with its own examples.

        A command with one form takes the docstring's examples; a command with several names
        the examples of each form in form_examples."""
        forms = self.forms
        found = []
        for usage, description in forms:
            examples = self.form_examples.get(usage, ())
            if not examples and len(forms) == 1:
                examples = self.examples
            summary = self.summaries.get(usage, "") or (self.summary if len(forms) == 1 else "")
            found.append(Form(usage, description, summary, self._lines(examples)))
        return tuple(found)

    @staticmethod
    def _lines(examples) -> tuple:
        """One example per line: `rover a; rover b` is two."""
        return tuple(part.strip() for line in examples for part in line.split("; ") if part.strip())

    @property
    def examples(self) -> tuple:
        """The lines after "Example:" in the class docstring, without the >>> prompt.

        Example: rover help sim
        """
        found, taking = [], False
        for line in (inspect.getdoc(type(self)) or "").splitlines():
            head, mark, rest = line.partition("Example")
            if mark and not head.strip() and ":" in rest:
                rest = rest.partition(":")[2].strip()
                taking = not rest
                if rest:
                    found.append(rest)
            elif taking and line.startswith(" ") and line.strip():
                found.append(line.strip().removeprefix(">>> "))
            else:
                taking = False
        return tuple(found)

    @property
    def completions(self) -> list:
        """Words that tab completion offers after the command name: fixed words and options."""
        words = [
            word
            for usage, _ in self.forms
            for found in usage.split()[1:]
            if WORD.fullmatch(found) and found != self.name
            for word in found.split("|")
        ]
        if not self.passthrough:
            parser = argparse.ArgumentParser(add_help=False)
            self.arguments(parser)
            for action in parser._actions:
                words += action.option_strings or list(action.choices or ())
        return list(dict.fromkeys(words))

    def arguments(self, parser):  # noqa: B027 (a command without arguments keeps this)
        """Add the command's arguments to its argparse parser."""

    def documented(self, parser):
        """Add the arguments that `rover help` explains. A passthrough command may give more."""
        if not self.passthrough:
            self.arguments(parser)

    @abstractmethod
    def run(self, args) -> int:
        """Do the work and return the exit code."""
