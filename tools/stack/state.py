"""What this computer remembers of the levels it started: pid files, logs and the lock."""

import fcntl
import os
import signal
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path


class LockHeld(Exception):
    """Another `rover up` is starting levels here."""


@dataclass(frozen=True)
class StateFolder:
    """~/.rover: levels/<level>.pid, logs/<level>.log and lock."""

    root: Path

    def pid_file(self, level) -> Path:
        return self.root / "levels" / f"{level}.pid"

    def log_file(self, level) -> Path:
        return self.root / "logs" / f"{level}.log"

    @property
    def lock_file(self) -> Path:
        return self.root / "lock"

    def prepare(self):
        for folder in ("levels", "logs"):
            (self.root / folder).mkdir(parents=True, exist_ok=True)


class RunLock:
    """An exclusive lock on ~/.rover/lock while this program starts levels.

    Example:
        >>> with RunLock(state.lock_file):
        ...     start_levels()
    """

    def __init__(self, path: Path):
        self._path = path
        self._file = None

    def __enter__(self):
        self._path.parent.mkdir(parents=True, exist_ok=True)
        self._file = open(self._path, "w")
        try:
            fcntl.flock(self._file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            self._file.close()
            raise LockHeld("another `rover up` is starting levels on this computer") from error
        return self

    def __exit__(self, *_):
        fcntl.flock(self._file, fcntl.LOCK_UN)
        self._file.close()


class Processes:
    """Starts a detached process group and ends it. The one place that touches processes."""

    def start(self, words, log: Path, env, cwd) -> int:
        """Run words in a new session, its output into log; the pid is the group's id."""
        with open(log, "ab") as out:
            process = subprocess.Popen(
                [str(w) for w in words],
                cwd=cwd,
                env={**os.environ, **env},
                stdin=subprocess.DEVNULL,
                stdout=out,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        return process.pid

    @staticmethod
    def alive(pid) -> bool:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        return not Processes._zombie(pid)

    @staticmethod
    def _zombie(pid) -> bool:
        try:
            return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] == "Z"
        except (OSError, IndexError):
            return False

    @staticmethod
    def send(pid, number):
        """A signal to the whole process group of pid."""
        try:
            os.killpg(pid, number)
        except ProcessLookupError:
            pass

    INTERRUPT, TERMINATE = signal.SIGINT, signal.SIGTERM


class Pids:
    """The pid files of the levels: the pid, then the log, one per line."""

    def __init__(self, state: StateFolder, processes, clock=time.time):
        self._state = state
        self._processes = processes
        self._clock = clock

    def write(self, level, pid, log):
        self._state.prepare()
        self._state.pid_file(level).write_text(f"{pid}\n{log}\n", encoding="utf-8")

    def read(self, level):
        """(pid, log path) of the level, None without a pid file."""
        path = self._state.pid_file(level)
        try:
            pid, log = path.read_text(encoding="utf-8").split("\n")[:2]
            return int(pid), Path(log)
        except (OSError, ValueError):
            return None

    def alive(self, level) -> bool:
        found = self.read(level)
        return bool(found) and self._processes.alive(found[0])

    def forget(self, level):
        self._state.pid_file(level).unlink(missing_ok=True)

    def log(self, level) -> Path:
        found = self.read(level)
        return found[1] if found else self._state.log_file(level)

    def since(self, level) -> str:
        """How long the level has run, as "12 min"; empty when it was not started here."""
        if not self.alive(level):
            return ""
        seconds = max(0, self._clock() - self._state.pid_file(level).stat().st_mtime)
        for unit, size in (("d", 86400), ("h", 3600), ("min", 60)):
            if seconds >= size:
                return f"{int(seconds // size)} {unit}"
        return f"{int(seconds)} s"

    def sharing(self, level) -> list:
        """The other levels with the same pid file content: they share one launch."""
        found = self.read(level)
        if not found:
            return []
        folder = self._state.pid_file(level).parent
        return [
            p.stem
            for p in sorted(folder.glob("*.pid"))
            if p.stem != level and self.read(p.stem) and self.read(p.stem)[0] == found[0]
        ]
