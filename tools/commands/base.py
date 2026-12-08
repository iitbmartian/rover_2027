"""What every command receives and offers."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path

from app.settings import Settings
from shell.host import Shell
from shell.ros import RosShell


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

    def arguments(self, parser):  # noqa: B027 (a command without arguments keeps this)
        """Add the command's arguments to its argparse parser."""

    @abstractmethod
    def run(self, args) -> int:
        """Do the work and return the exit code."""
