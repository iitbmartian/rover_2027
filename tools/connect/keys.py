"""The SSH key of this laptop for the rover, and installing it on a computer."""

import socket
from pathlib import Path

from .ssh_profiles import KEY


class Keys:
    """Makes ~/.ssh/rover_ed25519 once and adds it to the computers.

    Example:
        >>> Keys(Path.home() / ".ssh", run).install("<user>@<address>")
        0
    """

    def __init__(self, folder, run):
        """run: takes a command line, shows and runs it, and returns its exit code."""
        self.path = Path(folder) / KEY
        self._run = run

    def make(self) -> int:
        """An existing key is kept. The comment names this laptop, to remove a lost one."""
        if self.path.is_file():
            return 0
        self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        comment = f"rover-{socket.gethostname()}"
        words = ["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", comment, "-f", self.path]
        return self._run(words)

    def accepted(self, target) -> bool:
        """The computer lets this key in. No other key, config file or open connection helps."""
        options = ["BatchMode=yes", "IdentitiesOnly=yes", "ControlPath=none", "ConnectTimeout=5"]
        words = [word for option in options for word in ("-o", option)]
        return (
            self._run(["ssh", "-q", "-F", "/dev/null", *words, "-i", self.path, target, "true"])
            == 0
        )

    def leave_name(self, target, name) -> int:
        """Tell the computer which one it is, so that `rover up` works in a shell on it. A name it
        already has stays."""
        script = (
            'f="$HOME/.config/rover/computers.yaml"; '
            '{ [ -f "$f" ] && grep -q "^this:" "$f"; } || '
            f'{{ mkdir -p "${{f%/*}}" && echo "this: {name}" >> "$f"; }}'
        )
        words = ["ssh", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]
        return self._run([*words, "-i", self.path, target, script])

    def install(self, target) -> int:
        """Asks for the password of the computer once, when the key is not there yet."""
        if self.accepted(target):
            return 0
        # -f: without it another key that opens the computer counts as this one
        code = self._run(["ssh-copy-id", "-f", "-i", f"{self.path}.pub", target])
        return code or (0 if self.accepted(target) else 1)
