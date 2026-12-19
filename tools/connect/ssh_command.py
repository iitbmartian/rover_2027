"""The ssh command lines of every tool, so all of them connect the same way."""

import os
import re
import shlex

SSH_FAILED = 255  # exit code of ssh itself
TARGET = re.compile(r"[A-Za-z0-9_][\w.-]*(@[A-Za-z0-9][\w.:-]*)?")  # never an option of ssh


class SshCommand:
    """Builds command lines for one computer; it runs none.

    Example:
        >>> SshCommand("<user>@<address>").run("date")
        ['ssh', '-o', 'BatchMode=yes', ..., '<user>@<address>', 'date']
    """

    def __init__(self, target, ask=False):
        """ask: ssh may ask for a password, for a tool that a person started in a terminal."""
        self.target = target
        self._ask = ask

    @property
    def options(self) -> list:
        """A short timeout, and one connection that the following commands share."""
        socket = os.path.join(os.environ.get("XDG_RUNTIME_DIR", "/tmp"), "rover-%C")
        options = [] if self._ask else ["BatchMode=yes"]
        options += ["ConnectTimeout=4", "ServerAliveInterval=2", "ServerAliveCountMax=3"]
        options += ["ControlMaster=auto", "ControlPersist=30", f"ControlPath={socket}"]
        return self._words(options)

    def run(self, script) -> list:
        """Run a shell script there."""
        return ["ssh", *self.options, self.target, script]

    def terminal(self, script) -> list:
        """Run it with this terminal; a weak radio link has 15 s to come back. It may ask for a
        password."""
        options = ["ConnectTimeout=5", "ServerAliveInterval=5", "ServerAliveCountMax=3"]
        return ["ssh", "-t", *self._words(options), self.target, script]

    @property
    def shell(self) -> str:
        """The value of `rsync -e`."""
        return shlex.join(["ssh", *self.options])

    @staticmethod
    def _words(options) -> list:
        return [word for option in options for word in ("-o", option)]

    @staticmethod
    def valid(target) -> bool:
        return bool(TARGET.fullmatch(target))

    @staticmethod
    def folder(path) -> str:
        """A folder as a word of the far shell; a leading ~/ stays the far home folder."""
        if path == "~":
            return path
        return "~/" + shlex.quote(path[2:]) if path.startswith("~/") else shlex.quote(path)
