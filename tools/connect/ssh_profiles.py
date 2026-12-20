"""~/.ssh/config.d/rover: one entry per computer, so that `ssh rover-pi` works everywhere."""

import os
from pathlib import Path

INCLUDE = "Include config.d/rover"
KEY = "rover_ed25519"
# a key that already opens the computer keeps working while the rover's own is not installed yet
KEYS = (KEY, "id_ed25519", "id_ecdsa", "id_rsa")


class SshProfiles:
    """Writes the entries, and the one Include line of ~/.ssh/config that reads them.

    Example:
        >>> SshProfiles(Path.home() / ".ssh").write(computers)
    """

    def __init__(self, folder):
        self.folder = Path(folder)
        self.path = self.folder / "config.d" / "rover"

    @staticmethod
    def alias(name) -> str:
        return f"rover-{name}"

    def text(self, computers) -> str:
        """The address is a name of the entry too: the tools that use it get the same keys."""
        keys = [key for key in KEYS if key == KEY or (self.folder / key).is_file()]
        lines = ["# Written by `rover connect --setup`; change the values with the same command."]
        for name in computers.names:
            computer = computers.get(name)
            if not computer.address:
                continue
            lines += ["", f"Host {self.alias(name)} {computer.address}"]
            lines.append(f"  HostName {computer.address}")
            lines += [f"  User {computer.user}"] if computer.user else []
            lines += [f"  IdentityFile ~/.ssh/{key}" for key in keys]
            lines += ["  ConnectTimeout 5", "  ServerAliveInterval 5", "  ServerAliveCountMax 3"]
        return "\n".join(lines) + "\n"

    def write(self, computers):
        for folder in (self.folder, self.path.parent):
            folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        self._save(self.path, self.text(computers))
        config = self.folder / "config"
        before = config.read_text(encoding="utf-8") if config.is_file() else ""
        if INCLUDE not in (line.strip() for line in before.splitlines()):
            # at the top: below a Host line it would count for that host alone
            self._save(config, f"{INCLUDE}\n\n{before}" if before else f"{INCLUDE}\n")

    def refresh(self, computers):
        """Follow a changed address, on a laptop that was set up."""
        if self.path.is_file():
            self.write(computers)

    @staticmethod
    def _save(path, text):
        if not path.exists():
            os.close(os.open(path, os.O_WRONLY | os.O_CREAT, 0o600))
        path.write_text(text, encoding="utf-8")
