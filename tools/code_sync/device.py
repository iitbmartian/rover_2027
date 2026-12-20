"""One rover computer and its checkout: what a version would change there, and taking it."""

import json
import os
import subprocess
import time
from dataclasses import dataclass, field, replace
from pathlib import Path

from connect.far_programs import running_names, running_script
from connect.ssh_command import SshCommand

from .folder import CodeFolder
from .packages import Build, PackagePlan
from .store import CodeStore, StoreError, changes

REFUSED = (
    "",
    "~",
    "~/",
    "/",
    ".",
)  # taking a version there would empty the home folder or the disk


@dataclass(frozen=True)
class Order:
    """What a laptop asks for. It travels as JSON."""

    version: str  # the commit
    number: int = 0
    never: tuple = ()
    look: bool = False  # only say what would change
    agreed: bool = False  # a person saw that files made there are replaced
    force: bool = False  # also while rover programs run there
    build: bool = True
    every: bool = False  # build every package


@dataclass(frozen=True)
class Row:
    """One computer in the table of a sync. It travels as JSON."""

    computer: str
    state: str  # what happened, in words
    number: int = 0  # the version its files have
    good: bool = True  # it has the version, or would take it
    files: int = 0  # changed by this version
    own: tuple = ()  # files made or changed there by hand
    lines: tuple = ()  # the end of a failed build


@dataclass(frozen=True)
class Taken:
    """~/.rover/code.json: the versions this computer has."""

    applied: str = ""  # its files are of this version
    applying: str = ""  # a copy of this one began
    built: str = ""  # the last one that was built without a fault


@dataclass
class Device:
    """Runs on the computer itself.

    Example:
        >>> Device("pi", "~/rover_2027", home).take(Order(version, 42, never))
        Row(computer='pi', state='built rover_teleop', number=42, ...)
    """

    name: str
    checkout: str
    home: Path = field(default_factory=Path.home)
    store: CodeStore = None

    def __post_init__(self):
        if self.checkout.strip() in REFUSED:
            raise StoreError(f"{self.checkout!r} is no folder of its own")
        self.store = self.store or CodeStore(self.home / ".rover" / "code.git").open()
        path = self.checkout
        self.root = self.home / path[2:] if path.startswith("~/") else Path(path)
        self._file = self.home / ".rover" / "code.json"

    # -- what it has ---------------------------------------------------------------------------
    def taken(self) -> Taken:
        try:
            return Taken(**json.loads(self._file.read_text(encoding="utf-8")))
        except FileNotFoundError:
            return Taken()
        except (OSError, ValueError, TypeError) as error:
            raise StoreError(f"{self._file} cannot be read: {error}") from error

    def _remember(self, taken):
        new = self._file.with_suffix(".new")
        new.write_text(json.dumps(taken.__dict__), encoding="utf-8")
        os.replace(new, self._file)

    def running(self) -> list:
        script = running_script(SshCommand.folder(str(self.root)))
        done = subprocess.run(["bash", "-c", script], capture_output=True, text=True, check=True)
        return running_names(done.stdout)

    def _own(self, now, wanted, taken) -> list:
        """Files that no version put there, and that the new one replaces or deletes."""
        known = [self.store.entries(v) for v in (taken.applied, taken.applying) if v]
        return sorted(
            path
            for path, entry in now.items()
            if wanted.get(path) != entry and all(k.get(path) != entry for k in known)
        )

    # -- taking a version ----------------------------------------------------------------------
    def take(self, order) -> Row:
        taken = self.taken()
        here = CodeFolder(self.root, tuple(order.never))
        now, wanted = here.entries(self.store), self.store.entries(order.version)
        if now and "tools/rover" not in now:
            raise StoreError(f"{self.checkout} holds something else than this repository")
        own, todo = self._own(now, wanted, taken), changes(now, wanted)
        had = self.store.number(taken.applied)
        row = Row(self.name, "", had, files=len(todo), own=tuple(own))
        running = self.running() if todo or taken.built != order.version else []
        if running and not order.force:
            return replace(row, state=f"waits: {', '.join(running)} runs there", good=order.look)
        if order.look:
            return replace(row, state="would change" if todo else "has these files")
        if own and not order.agreed:
            return replace(row, state="has files of its own, nothing is replaced", good=False)
        if own:
            kept = self.home / ".rover" / "kept" / time.strftime("%Y-%m-%d_%H-%M-%S")
            here.keep(own, kept)
        self._remember(replace(taken, applying=order.version))
        here.bring(self.store, now, wanted)
        taken = Taken(order.version, "", taken.built)
        self._remember(taken)
        row = replace(row, number=order.number)
        row = self._built(order, taken, row)
        return replace(row, state=f"{row.state}; own files are in {kept}") if own else row

    def _built(self, order, taken, row) -> Row:
        if order.every or not taken.built:
            build = Build(every=True)
        else:
            before, after = (self.store.entries(v) for v in (taken.built, order.version))
            build = PackagePlan(self.root).build(changes(before, after))
        if build and not order.build:
            return replace(row, state=f"not built: {build.told}")
        if build:
            script = build.script(SshCommand.folder(str(self.root)))
            done = subprocess.run(["bash", "-c", script], capture_output=True, text=True)
            if done.returncode:
                lines = tuple((done.stdout + done.stderr).strip().splitlines()[-15:])
                return replace(row, state="the build failed", good=False, lines=lines)
        self._remember(replace(taken, built=order.version))
        return replace(row, state=f"built {build.told}" if build else "up to date")
