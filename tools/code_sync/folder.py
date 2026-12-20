"""The folder of the repository on one computer: what is in it, and bringing a version into it."""

import os
import shutil
from dataclasses import dataclass
from pathlib import Path

from .store import StoreError, changes

STAGE = ".rover-new"  # inside the folder, so that a move into place is one step of the disk


@dataclass(frozen=True)
class CodeFolder:
    """A checkout without what is never copied.

    Example:
        >>> CodeFolder(Path("~/rover_2027").expanduser(), ("/build", ".git")).entries(store)
        {'README.md': ('100644', '3b18e5...'), ...}
    """

    root: Path
    never: tuple = ()  # "/build": below the folder; "build": that name anywhere

    def files(self) -> dict:
        """{path: mode of git} of every file and link."""
        found, left = {}, [""]
        while left:
            above = left.pop()
            for item in os.scandir(self.root / above):
                path = f"{above}{item.name}"
                if item.name in self.never or f"/{path}" in self.never or item.name == STAGE:
                    continue
                if item.is_symlink():
                    found[path] = "120000"
                elif item.is_dir():
                    left.append(f"{path}/")
                elif item.is_file():
                    found[path] = "100755" if item.stat().st_mode & 0o100 else "100644"
                if "\n" in path or path.startswith('"'):
                    raise StoreError(f"{path!r}: rename it, its name cannot be copied")
        return found

    def entries(self, store) -> dict:
        return store.add(self.root, self.files()) if self.root.is_dir() else {}

    def bring(self, store, now, wanted):
        """Turn the entries `now` into `wanted`. Nothing is replaced until every file is here."""
        todo = changes(now, wanted)
        stage = self.root / STAGE
        shutil.rmtree(stage, ignore_errors=True)
        stage.mkdir(parents=True)
        try:
            coming = [path for kind, path in todo if kind != "deleted"]
            contents = store.contents(wanted[path][1] for path in coming)
            for number, path in enumerate(coming):
                mode, name = wanted[path]
                self._make(stage / str(number), mode, contents[name])
            for kind, path in todo:
                if kind == "deleted":
                    (self.root / path).unlink(missing_ok=True)
                    self._drop_empty((self.root / path).parent)
            for number, path in enumerate(coming):
                place = self.root / path
                if place.is_dir() and not place.is_symlink():
                    raise StoreError(f"{place} is a folder there and a file here: move it away")
                place.parent.mkdir(parents=True, exist_ok=True)
                os.replace(stage / str(number), place)
        finally:
            shutil.rmtree(stage, ignore_errors=True)
        return todo

    def keep(self, paths, place):
        """Copy files aside before they are replaced."""
        for path in paths:
            copy = Path(place, path)
            copy.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(self.root / path, copy, follow_symlinks=False)

    @staticmethod
    def _make(place, mode, content):
        if mode == "120000":
            os.symlink(os.fsdecode(content), place)
            return
        with open(place, "wb") as file:
            file.write(content)
            file.flush()
            os.fsync(file.fileno())
        place.chmod(0o755 if mode == "100755" else 0o644)

    def _drop_empty(self, folder):
        while folder != self.root:
            try:
                folder.rmdir()
            except OSError:
                return
            folder = folder.parent
