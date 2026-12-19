"""~/.config/rover/computers.yaml: what a laptop knows and the public repository does not."""

import os
import re
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .network import ComputersError, Network

# no leading dash: the target is a word of an ssh command line
WORD = re.compile(r"[A-Za-z0-9_<][A-Za-z0-9_.:<>-]*")
FOLDER = re.compile(r"[^\s\x00-\x1f-][^\x00-\x1f]*")
KEYS = ("address", "user", "checkout")
HEADER = """\
# Written by `rover connect --setup`; values changed by hand are kept. It stays on this computer.
"""


@dataclass(frozen=True)
class Own:
    """The content of the file."""

    this: str = ""  # which computer this one is
    network: str = ""  # the first three numbers of every address of the rover
    computers: dict = field(default_factory=dict)  # name: {address, user, checkout}


class OwnFile:
    """Reads and writes the file, checking every value.

    Example:
        >>> OwnFile(path).write(Own("laptop", "10.0.0", {"pi": {"user": "me"}}))
    """

    def __init__(self, path):
        self.path = Path(path)

    def read(self) -> Own:
        """What the file says; an empty Own when it is missing."""
        if not self.path.is_file():
            return Own()
        try:
            data = yaml.safe_load(self.path.read_text(encoding="utf-8")) or {}
        except (OSError, yaml.YAMLError) as error:
            raise ComputersError(f"{self.path} cannot be read: {error}") from error
        try:
            given = data.get("computers") or {}
            if not isinstance(given, dict):
                raise TypeError("computers is no table")
            own = Own(
                str(data.get("this") or ""),
                str(data.get("network") or ""),
                {
                    name: {key: str(value) for key, value in (body or {}).items()}
                    for name, body in given.items()
                },
            )
        except (TypeError, AttributeError, ValueError) as error:
            raise ComputersError(f"{self.path}: {error} (a value of the wrong kind)") from error
        self.check(own)
        return own

    def check(self, own):
        """ComputersError when a value cannot be used."""
        if own.network and not Network.valid_prefix(own.network):
            raise ComputersError(
                f"{self.path}: network {own.network!r} is not three numbers such as 10.0.0"
            )
        for name, values in own.computers.items():
            for key, value in values.items():
                if key not in KEYS:
                    raise ComputersError(
                        f"{self.path}: {name}: {key} is not one of {', '.join(KEYS)}"
                    )
                if not (FOLDER if key == "checkout" else WORD).fullmatch(value):
                    raise ComputersError(f"{self.path}: {name}: {value!r} is no {key}")

    def write(self, own):
        """Replace the file in one step, readable by this user alone."""
        self.check(own)
        data = {"this": own.this, "network": own.network, "computers": own.computers}
        text = HEADER + yaml.safe_dump({k: v for k, v in data.items() if v}, sort_keys=False)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        new = self.path.with_name(self.path.name + ".new")
        new.unlink(missing_ok=True)
        handle = os.open(new, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(handle, "w", encoding="utf-8") as file:
            file.write(text)
        new.replace(self.path)
