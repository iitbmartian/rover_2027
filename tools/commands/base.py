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

    def __init__(self, context: Context):
        self._context = context

    @property
    def forms(self) -> tuple:
        """(usage, description) of each row the command has in the index."""
        return ((self.usage or self.name, self.description),)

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

    @abstractmethod
    def run(self, args) -> int:
        """Do the work and return the exit code."""
