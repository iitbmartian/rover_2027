"""The boards under firmware/<chip>/<board>, each described by its board.yaml."""

from dataclasses import dataclass
from pathlib import Path

MANIFEST = "board.yaml"
LINKS = ("can", "udp", "tcp")
SHARED = "common"  # firmware/<chip>/common: code that boards share, no board of its own


@dataclass(frozen=True)
class Board:
    """One board folder. `data` is its board.yaml, `suite` the folder of its tests.

    Catalogue.of_repository(root).board("wrist").link  -> "can"
    """

    name: str
    chip: str
    folder: Path
    suite: Path
    data: dict

    @property
    def link(self):
        return self.data.get("link")

    @property
    def header(self):
        return self.data.get("header", "")

    @property
    def sources(self):
        return tuple(self.data.get("sources") or ())

    @property
    def build(self):
        return tuple(str(a) for a in self.data.get("build") or ())

    @property
    def drivers(self):
        return tuple(self.data.get("driver") or ())

    @property
    def settings(self):
        return self.data.get("settings") or {}

    @property
    def messages(self):
        return self.data.get("messages") or {}

    def ros_files(self):
        """The ROS YAML files, relative to the repository, that hold values of this board."""
        refs = [s.get("ros") for s in self.settings.values()] + list(self.messages.values())
        return {r["file"] for r in refs if r}


@dataclass(frozen=True)
class Catalogue:
    """Where boards and their suites are: the repository's, or the sample's."""

    firmware: Path
    suites: Path

    @classmethod
    def of_repository(cls, root):
        return cls(root / "firmware", root / "src" / "tests" / "ros2" / "firmware")

    def folders(self):
        found = self.firmware.glob("*/*")
        return sorted(
            p
            for p in found
            if p.is_dir()
            and not p.name.startswith(".")
            and p.name not in (SHARED, *self.imported(p.parent))
        )

    @staticmethod
    def imported(chip):
        """The folders <chip>/imported.txt names: projects kept as they came, not boards."""
        listed = chip / "imported.txt"
        if not listed.is_file():
            return set()
        lines = (line.strip() for line in listed.read_text().splitlines())
        return {line for line in lines if line and not line.startswith("#")}

    def projects(self):
        """(chip, name) of each folder that a <chip>/imported.txt lists and that is there."""
        chips = sorted(p for p in self.firmware.glob("*") if p.is_dir())
        return [(c.name, n) for c in chips for n in sorted(self.imported(c)) if (c / n).is_dir()]

    def names(self):
        return sorted({p.name for p in self.folders()})

    def chips(self, names):
        return sorted({p.parent.name for p in self.folders() if p.name in names})

    def load(self, folder):
        import yaml  # here: gate.py lists boards on a Python without PyYAML

        path = folder / MANIFEST
        data = yaml.safe_load(path.read_text(encoding="utf-8")) if path.is_file() else {}
        return Board(folder.name, folder.parent.name, folder, self.suites / folder.name, data or {})

    def board(self, name):
        for folder in self.folders():
            if folder.name == name:
                return self.load(folder)
        raise KeyError(f"no board named {name} under {self.firmware}")

    def selected(self, boards):
        """The names of "all", or of a space separated list."""
        return self.names() if boards == "all" else boards.split()
