"""Nodes of this checkout whose launch is gone: a launch that crashed can leave them running."""

import os
import signal
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Leftover:
    pid: int
    node: str


class Leftovers:
    """Finds and ends them. Only programs of this user, from the install folder of this checkout,
    whose parent has ended: a node that a person or a launch still holds is never one.

    Example:
        Leftovers(repo).end(wait=10.0)  # ["brake", "wheel_controller"]
    """

    def __init__(self, repo, proc=Path("/proc"), kill=os.kill, clock=time.monotonic, sleep=None):
        self._install = f"{Path(repo).resolve()}/install/"
        self._proc, self._kill = Path(proc), kill
        self._clock, self._sleep = clock, sleep or time.sleep

    def find(self) -> list:
        found = []
        for folder in self._proc.iterdir():
            if not folder.name.isdigit():
                continue
            try:
                words = (folder / "cmdline").read_bytes().decode(errors="replace").split("\0")
                mine = folder.stat().st_uid == os.getuid()
                parent = self._parent(folder)
            except (OSError, ValueError, IndexError):  # it ended while we looked
                continue
            ours = any(word.startswith(self._install) for word in words[:2])
            if mine and ours and "--ros-args" in words and self._is_init(parent):
                found.append(Leftover(int(folder.name), self._node(words)))
        return sorted(found, key=lambda left: left.node)

    def end(self, wait) -> list:
        """The names of those that were there. SIGINT, then SIGTERM after `wait` s."""
        found = self.find()
        for number in (signal.SIGINT, signal.SIGTERM):
            deadline = self._clock() + wait
            for left in self._still(found):
                try:
                    self._kill(left.pid, number)
                except ProcessLookupError:
                    pass
            while self._still(found) and self._clock() < deadline:
                self._sleep(0.2)
            if not self._still(found):
                break
        return [left.node for left in found]

    def _still(self, found) -> list:
        now = set(self.find()) if found else set()
        return [left for left in found if left in now]

    @staticmethod
    def _parent(folder) -> int:
        # the program name in brackets may hold spaces and brackets
        return int((folder / "stat").read_text().rsplit(")", 1)[1].split()[1])

    def _is_init(self, pid) -> bool:
        """The one that takes in programs without a parent: init, or systemd of the user."""
        if pid == 1:
            return True
        try:
            return (self._proc / str(pid) / "comm").read_text().strip() == "systemd"
        except OSError:
            return False

    @staticmethod
    def _node(words) -> str:
        named = next((w for w in words if w.startswith("__node:=")), "")
        return named.partition(":=")[2] or Path(words[0]).name


if __name__ == "__main__":  # rover stack stop
    for name in Leftovers(Path(__file__).resolve().parents[2]).end(wait=8.0):
        print(f"stopped {name}: its launch was gone")
