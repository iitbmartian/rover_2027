"""Run a command with ROS and, when built, this workspace sourced."""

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

    def run(self, command, check=True, cwd=None) -> int:
        """cwd: where relative paths in the command start, the repository by default."""
        self.require()
        self._shell.show(" ".join(str(c) for c in command))
        workspace = f'"{self._shell.repo / self._settings.workspace_script}"'
        sourced = f"source {self._settings.setup_script}; [ -f {workspace} ] && source {workspace}"
        words = ["bash", "-c", f'{sourced}; exec "$@"', "rover", *command]
        return self._shell.execute(words, check=check, cwd=cwd)
