"""How a calibration runs a motor: the block runs of configs/mobility/calibration/runs.yaml."""

import math
from dataclasses import dataclass, fields
from pathlib import Path

import yaml


@dataclass(frozen=True)
class RunSettings:
    """The meaning of each value is beside it in the file.

    Example:
        settings = RunSettings.read("configs/mobility/calibration/runs.yaml")
        settings.duty, settings.seconds
    """

    duty: float
    seconds: float
    hold: float
    still_seconds: float
    still_counts: float
    record_folder: str

    def __post_init__(self):
        if not isinstance(self.record_folder, str) or not self.record_folder:
            raise ValueError(f"record_folder {self.record_folder!r} is not a folder")
        for name in ("duty", "seconds", "hold", "still_seconds", "still_counts"):
            value = getattr(self, name)
            number = isinstance(value, int | float) and not isinstance(value, bool)
            if not (number and math.isfinite(value) and value > 0):
                raise ValueError(f"{name} {value!r} is not a number above 0")

    @property
    def folder(self):
        """The record folder as a Path."""
        return Path(self.record_folder).expanduser()

    @classmethod
    def read(cls, path):
        """ValueError names the file and what is wrong in it."""
        try:
            tree = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
            values = tree.get("runs") or {}
            wrong = set(values) ^ {field.name for field in fields(cls)}
            if wrong:
                raise ValueError(f"missing or unknown in runs: {', '.join(sorted(wrong))}")
            return cls(**values)
        except (ValueError, yaml.YAMLError) as error:
            raise ValueError(f"{path}: {error}") from error
