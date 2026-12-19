"""How the steering of each wheel is turned for a harmonics fit: the block harmonics of
configs/mobility/calibration/runs.yaml."""

import math
from dataclasses import dataclass, fields
from pathlib import Path

import yaml
from rover_node_kit.values.wheels import WHEELS


@dataclass(frozen=True)
class HarmonicSettings:
    """The settings of one wheel.

    Example:
        settings = HarmonicSettings.read("configs/mobility/calibration/runs.yaml", "fl")
        settings.duty, settings.ways
    """

    duty: float
    passes: int  # from one end to the other and back
    pass_seconds: float  # s of one way at most

    def __post_init__(self):
        for name in ("duty", "pass_seconds"):
            value = getattr(self, name)
            number = isinstance(value, int | float) and not isinstance(value, bool)
            if not (number and math.isfinite(value) and value > 0):
                raise ValueError(f"{name} {value!r} is not a number above 0")
        if self.duty > 1:
            raise ValueError(f"duty {self.duty} is above 1")
        if not isinstance(self.passes, int) or isinstance(self.passes, bool) or self.passes < 1:
            raise ValueError(f"passes {self.passes!r} is not a whole number above 0")

    @property
    def ways(self):
        """The duty of every run: there and back, passes times."""
        return (self.duty, -self.duty) * self.passes

    @classmethod
    def read(cls, path, wheel, duty=None):
        """The defaults with what this wheel has different; duty replaces that of the file.
        ValueError names the file and what is wrong in it."""
        try:
            tree = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
            return cls._of(tree.get("harmonics"), wheel, duty)
        except (ValueError, yaml.YAMLError) as error:
            raise ValueError(f"{path}: {error}") from error

    @classmethod
    def _of(cls, tree, wheel, duty):
        if not isinstance(tree, dict) or set(tree) != {"defaults", "wheels"}:
            raise ValueError("harmonics has to hold defaults and wheels, and nothing else")
        defaults, wheels = tree["defaults"] or {}, tree["wheels"] or {}
        unknown = sorted(set(wheels) - set(WHEELS))
        if unknown:
            raise ValueError(f"{', '.join(map(str, unknown))} is not one of {list(WHEELS)}")
        values = {**defaults, **(wheels.get(wheel) or {})}
        names = {f.name for f in fields(cls)}
        if set(values) != names:
            wrong = ", ".join(sorted(map(str, set(values) ^ names)))
            raise ValueError(f"missing or unknown for {wheel}: {wrong}")
        return cls(**{**values, **({} if duty is None else {"duty": duty})})
