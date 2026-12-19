"""Where the dashboard's server of this laptop is, for the panel: it then uses the same bench."""

import json
import os
from dataclasses import asdict, dataclass
from pathlib import Path

FOLDER = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "rover"


@dataclass(frozen=True)
class ServerAddress:
    """One running `rover up`."""

    port: int
    token: str  # it can move the rover: only this user may read the file
    domain: int
    sim: str  # "" for the real rover
    pid: int


class ServerFile:
    """Written by `rover up` while it runs, read by the panel.

    Example:
        ServerFile().write(ServerAddress(8766, token, 10, "", os.getpid()))
        ServerFile().read()  # None when no dashboard runs
    """

    def __init__(self, path=FOLDER / "server.json"):
        self._path = Path(path)

    def write(self, address):
        self._path.parent.mkdir(parents=True, exist_ok=True)
        self._path.unlink(missing_ok=True)
        handle = os.open(self._path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(handle, "w", encoding="utf-8") as file:
            json.dump(asdict(address), file)

    def read(self):
        """The ServerAddress, None when there is none or its program has ended."""
        try:
            address = ServerAddress(**json.loads(self._path.read_text(encoding="utf-8")))
            os.kill(address.pid, 0)
        except (OSError, ValueError, TypeError):
            return None
        return address

    def remove(self, pid):
        """Forget the server of this program, and not one that started since."""
        address = self.read()
        if address is not None and address.pid == pid:
            self._path.unlink(missing_ok=True)
