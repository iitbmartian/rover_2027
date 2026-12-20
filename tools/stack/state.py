"""What this computer remembers of the processes it started: pid files, logs and the lock."""

import fcntl
import json
import os
import signal
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path


class LockHeld(Exception):
    """Another `rover up` is starting processes here."""


@dataclass(frozen=True)
class StateFolder:
    """~/.rover: processes/<process>.pid, logs/<process>.log and lock."""

    root: Path

    def pid_file(self, process) -> Path:
        return self.root / "processes" / f"{process}.pid"

    def log_file(self, process) -> Path:
        return self.root / "logs" / f"{process}.log"

    @property
    def lock_file(self) -> Path:
        return self.root / "lock"

    def prepare(self):
        for folder in ("processes", "logs"):
            (self.root / folder).mkdir(parents=True, exist_ok=True)


class RunLock:
    """An exclusive lock on ~/.rover/lock while this program starts processes.

    Example:
        >>> with RunLock(state.lock_file):
        ...     start_processes()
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
            raise LockHeld("another `rover up` is starting processes on this computer") from error
        return self

    def __exit__(self, *_):
        fcntl.flock(self._file, fcntl.LOCK_UN)
        self._file.close()


class Programs:
    """Starts a detached program group and ends it. The one place that touches programs."""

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
        return not Programs._zombie(pid)

    @staticmethod
    def group_alive(pid) -> bool:
        """Whether a program of the group of pid runs, also when the launch itself has ended."""
        for stat in Path("/proc").glob("[0-9]*/stat"):
            try:
                state, _, group = stat.read_text().rsplit(")", 1)[1].split()[:3]
            except (OSError, ValueError, IndexError):  # it ended while we looked
                continue
            if group == str(pid) and state != "Z":
                return True
        return False

    @staticmethod
    def _zombie(pid) -> bool:
        try:
            return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] == "Z"
        except (OSError, IndexError):
            return False

    @staticmethod
    def send(pid, number):
        """A signal to the whole program group of pid."""
        try:
            os.killpg(pid, number)
        except ProcessLookupError:
            pass

    INTERRUPT, TERMINATE = signal.SIGINT, signal.SIGTERM


def boot_id() -> str:
    """Changes with every start of the computer: a pid of an earlier one means nothing."""
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return ""


class Pids:
    """The pid files of the processes: the pid, the log, then what else is known, one per line.

    words: the arguments of the launch. asked: a person named the process; without it the process
    only runs because another one needs it. simulator: what it runs on, "" for the rover."""

    def __init__(self, state: StateFolder, programs, clock=time.time, boot=boot_id, simulator=""):
        self._simulator = simulator
        self._boot = boot()
        self._state = state
        self._programs = programs
        self._clock = clock

    def write(self, process, pid, log, words=(), asked=True):
        self._state.prepare()
        more = json.dumps(
            {
                "words": list(words),
                "asked": asked,
                "boot": self._boot,
                "simulator": self._simulator,
            }
        )
        self._state.pid_file(process).write_text(f"{pid}\n{log}\n{more}\n", encoding="utf-8")

    def _more(self, process) -> dict:
        """The third line; a file of an older version has none."""
        try:
            text = self._state.pid_file(process).read_text(encoding="utf-8")
            return dict(json.loads(text.split("\n")[2]))
        except (OSError, ValueError, IndexError, TypeError):
            return {}

    def words(self, process):
        """The arguments its launch got, None when they are not known."""
        return self._more(process).get("words") if self.alive(process) else None

    def same_target(self, process) -> bool:
        """Whether it runs on the simulator, or the rover, of this command. An older file does not
        say: False."""
        return self._more(process).get("simulator") == self._simulator

    def asked(self, process) -> bool:
        return bool(self._more(process).get("asked", True))

    def ask(self, process):
        """A person named a process that already runs for another one: it now stays on its own."""
        found = self.read(process)
        if not found or self.asked(process):
            return
        path = self._state.pid_file(process)
        began = path.stat().st_mtime
        self.write(process, *found, self._more(process).get("words", ()))
        os.utime(path, (began, began))  # since() reads it

    def read(self, process):
        """(pid, log path) of the process, None without a pid file."""
        path = self._state.pid_file(process)
        try:
            pid, log = path.read_text(encoding="utf-8").split("\n")[:2]
            found = int(pid), Path(log)
        except (OSError, ValueError):
            return None
        boot = self._more(process).get("boot", self._boot)
        return found if boot == self._boot else None

    def alive(self, process) -> bool:
        found = self.read(process)
        return bool(found) and self._programs.alive(found[0])

    def forget(self, process):
        self._state.pid_file(process).unlink(missing_ok=True)

    def log(self, process) -> Path:
        found = self.read(process)
        return found[1] if found else self._state.log_file(process)

    def since(self, process) -> str:
        """How long the process has run, as "12 min"; empty when it was not started here."""
        if not self.alive(process):
            return ""
        seconds = max(0, self._clock() - self._state.pid_file(process).stat().st_mtime)
        for unit, size in (("d", 86400), ("h", 3600), ("min", 60)):
            if seconds >= size:
                return f"{int(seconds // size)} {unit}"
        return f"{int(seconds)} s"

    def sharing(self, process) -> list:
        """The other processes with the same pid file content: they share one launch."""
        found = self.read(process)
        if not found:
            return []
        folder = self._state.pid_file(process).parent
        return [
            p.stem
            for p in sorted(folder.glob("*.pid"))
            if p.stem != process and self.read(p.stem) and self.read(p.stem)[0] == found[0]
        ]
