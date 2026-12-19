"""Notices saved YAML files and keeps their text from before the save. No ROS."""

from dataclasses import dataclass
from pathlib import Path

PLACES = ("configs", "src/*/*/config", "src/*/*/*/config", "src/*/config")


@dataclass(frozen=True)
class Save:
    """One file that a save changed.

    Example:
        Save("configs/mobility/nodes/loops.yaml", before="...", after="...")
    """

    path: str  # below the checkout
    before: str
    after: str


class FileWatch:
    """Compares the files with the last look. Editors replace a file while saving: one that is
    missing or empty for a moment is looked at again later.

    Example:
        watch = FileWatch(repo)
        watch.saves()  # [Save(...)] since the last call
    """

    def __init__(self, repo, places=PLACES):
        self._repo, self._places = Path(repo), places
        self._stamps, self._texts = {}, {}
        for path in self._files():
            self._stamps[path] = self._stamp(path)
            self._texts[path] = path.read_text(encoding="utf-8", errors="replace")

    def _files(self):
        for place in self._places:
            for folder in self._repo.glob(place):
                yield from folder.rglob("*.yaml")

    @staticmethod
    def _stamp(path):
        found = path.stat()
        return found.st_mtime_ns, found.st_size, found.st_ino

    def saves(self):
        """The files whose text differs from the last look."""
        out = []
        for path in self._files():
            try:
                stamp = self._stamp(path)
                if self._stamps.get(path) == stamp:
                    continue
                text = path.read_text(encoding="utf-8", errors="replace")
            except OSError:
                continue
            if not text.strip():
                continue
            self._stamps[path] = stamp
            before = self._texts.get(path, "")
            self._texts[path] = text
            if text != before:
                out.append(Save(path.relative_to(self._repo).as_posix(), before, text))
        return out
