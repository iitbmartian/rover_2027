"""Run a command on this machine, or only show it."""

import os
import subprocess
import sys
import time
from pathlib import Path

from app.output import rich_wanted

from .echo import Echo


class Shell:
    """Prints each command, then runs it in the repository unless this is a dry run.

    Example:
        >>> Shell(repo, dry_run=True).run(["git", "lfs", "pull"])
        $ git lfs pull
        0
    """

    def __init__(self, repo: Path, dry_run: bool):
        self._repo = repo
        self._dry_run = dry_run

    @property
    def repo(self) -> Path:
        return self._repo

    @property
    def dry_run(self) -> bool:
        return self._dry_run

    def run(self, command, stdin=None, check=True) -> int:
        self.show(" ".join(str(c) for c in command) + (f" < {stdin}" if stdin else ""))
        if not stdin or self._dry_run:
            return self.execute(command, check=check)
        with open(self._repo / stdin, encoding="utf-8") as source:
            return self.execute(command, check=check, stdin=source)

    def sudo(self, command) -> int:
        root = getattr(os, "geteuid", lambda: None)() == 0
        return self.run(command if root else ["sudo", *command])

    def show(self, text):
        print(Echo.command(text), flush=True)

    def execute(self, command, check=True, stdin=None, cwd=None, timed=False) -> int:
        """Run without printing. A failure ends the program when check is set.

        timed: on a terminal with rich, say after the command how it ended and how long it took.
        Its output is not captured."""
        if self._dry_run:
            return 0
        words = [str(c) for c in command]
        began = time.monotonic()
        code = subprocess.run(words, cwd=cwd or self._repo, stdin=stdin).returncode
        if timed and rich_wanted():
            print(Echo.finish(code, time.monotonic() - began), flush=True)
        if check and code != 0:
            sys.exit(code)
        return code
