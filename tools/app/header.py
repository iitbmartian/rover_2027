"""The one line at the top of help and status: rover · branch · computer · domain."""

import subprocess
from pathlib import Path

from stack.computers import Computers, ComputersError


class Header:
    """rover · <branch> · <this computer> · ROS domain <n>, each part found when asked for.

    Example:
        >>> Header(repo, settings.processes).text().plain
        'rover · main · laptop · ROS domain 10'
    """

    UNNAMED = "unnamed"

    def __init__(self, repo: Path, settings=None, computer="", simulator=""):
        self._repo, self._settings = repo, settings
        self._computer, self._simulator = computer, simulator

    def branch(self) -> str:
        try:
            done = subprocess.run(
                ["git", "rev-parse", "--abbrev-ref", "HEAD"],
                cwd=self._repo,
                capture_output=True,
                text=True,
                timeout=3,
            )
        except (OSError, subprocess.SubprocessError):
            return "no branch"
        return done.stdout.strip() or "no branch"

    def computers(self):
        """(this computer's name or "unnamed", the ROS domain or "?")."""
        if self._settings is None:
            return self._computer or self.UNNAMED, "?"
        try:
            own = Path(self._settings.addresses).expanduser()
            known = Computers.load(self._repo / self._settings.computers, own)
        except ComputersError:
            return self._computer or self.UNNAMED, "?"
        try:
            this = known.this(self._computer)
        except ComputersError:
            this = self._computer or self.UNNAMED
        return this, known.domain_for(self._simulator)

    def text(self):
        """The line as a rich Text; rich is imported here, the command starts without it."""
        from rich.text import Text

        from .theme import Theme

        this, domain = self.computers()
        text = Text("rover", Theme.NAME)
        for part in (self.branch(), this, f"ROS domain {domain}"):
            text.append(" · ", Theme.DIM)
            text.append(part)
        return text
