"""Run a command with ROS and, when built, this workspace sourced."""

import os
import subprocess
import sys
from pathlib import Path


class RosShell:
    """A Shell whose commands see the ROS installation and the workspace."""

    def __init__(self, shell, settings):
        self._shell = shell
        self._settings = settings

    @property
    def built(self) -> bool:
        return (self._shell.repo / self._settings.workspace_script).exists()

    def require(self):
        """Stop when ROS is not installed."""
        if not self._shell.dry_run and not Path(self._settings.setup_script).exists():
            sys.exit(self._settings.install_help)

    def words(self, command) -> list:
        """The bash command line that runs `command` with ROS and the workspace sourced."""
        workspace = f'"{self._shell.repo / self._settings.workspace_script}"'
        sourced = f"source {self._settings.setup_script}; [ -f {workspace} ] && source {workspace}"
        return ["bash", "-c", f'{sourced}; exec "$@"', "rover", *[str(c) for c in command]]

    def run(self, command, check=True, cwd=None, timed=False) -> int:
        """cwd: where relative paths in the command start, the repository by default.
        timed: a long command that says on a terminal how it ended and how long it took."""
        self.require()
        self._shell.show(" ".join(str(c) for c in command))
        if timed:
            return self._shell.execute(self.words(command), check=check, cwd=cwd, timed=True)
        return self._shell.execute(self.words(command), check=check, cwd=cwd)

    def output(self, command, domain=None, timeout=15.0):
        """(exit code, text) of a command that is not shown. A dry run gives (0, "")."""
        if self._shell.dry_run:
            return 0, ""
        self.require()
        env = {**os.environ, **({"ROS_DOMAIN_ID": str(domain)} if domain is not None else {})}
        try:
            done = subprocess.run(
                self.words(command),
                cwd=self._shell.repo,
                env=env,
                capture_output=True,
                text=True,
                timeout=timeout,
            )
        except subprocess.TimeoutExpired:
            return 124, ""
        return done.returncode, done.stdout
