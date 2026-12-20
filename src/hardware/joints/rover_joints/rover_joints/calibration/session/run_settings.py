"""How the calibration turns a motor: the block `runs` of calibration/runs.yaml."""

import math
from dataclasses import dataclass, fields
from pathlib import Path

import yaml


def _number(name, value, above=0.0, whole=False):
    """The value when it is a number above `above` (a whole number when asked)."""
    kind = int if whole else int | float
    if not (isinstance(value, kind) and not isinstance(value, bool) and math.isfinite(value)):
        raise ValueError(f"{name} {value!r} is not a {'whole ' if whole else ''}number")
    if not value > above:
        raise ValueError(f"{name} {value!r} is not above {above}")
    return value


class _Block:
    """A block of runs.yaml that is made from a dict with exactly the names of its fields."""

    @classmethod
    def of(cls, name, values):
        names = {f.name for f in fields(cls)}
        if not isinstance(values, dict) or set(values) != names:
            wrong = sorted(set(values) ^ names) if isinstance(values, dict) else sorted(names)
            raise ValueError(f"runs.{name}: missing or unknown: {', '.join(wrong)}")
        return cls(**values)


@dataclass(frozen=True)
class SignRun(_Block):
    """Step signs: the wheel is turned a little each way."""

    duty: float
    seconds: float

    def __post_init__(self):
        _number("signs.duty", self.duty)
        if self.duty > 1.0:
            raise ValueError(f"signs.duty {self.duty} is above 1")
        _number("signs.seconds", self.seconds)


@dataclass(frozen=True)
class SweepRun(_Block):
    """Step steering sweep: end to end and back, the drive motor still."""

    duty: float
    passes: int
    pass_seconds: float
    still_seconds: float
    still_counts: float

    def __post_init__(self):
        _number("sweep.duty", self.duty)
        if self.duty > 1.0:
            raise ValueError(f"sweep.duty {self.duty} is above 1")
        _number("sweep.passes", self.passes, above=1, whole=True)  # the last is not fitted
        for name in ("pass_seconds", "still_seconds", "still_counts"):
            _number(f"sweep.{name}", getattr(self, name))


@dataclass(frozen=True)
class ZeroRun(_Block):
    """Step zero: the mean of the magnet over `seconds`."""

    seconds: float

    def __post_init__(self):
        _number("zero.seconds", self.seconds)


@dataclass(frozen=True)
class TurnRun(_Block):
    """The turn buttons of step zero: the motor brings the steering to straight ahead."""

    duty: float
    small_seconds: float
    large_seconds: float

    def __post_init__(self):
        _number("turn.duty", self.duty)
        if self.duty > 1.0:
            raise ValueError(f"turn.duty {self.duty} is above 1")
        _number("turn.small_seconds", self.small_seconds)
        _number("turn.large_seconds", self.large_seconds)


@dataclass(frozen=True)
class FilterRun(_Block):
    """The filter window: a rest, then the steering back and forth at each speed."""

    rest_seconds: float
    speeds: tuple
    duty: float

    def __post_init__(self):
        _number("filter.rest_seconds", self.rest_seconds)
        _number("filter.duty", self.duty)
        if self.duty > 1.0:
            raise ValueError(f"filter.duty {self.duty} is above 1")
        if not isinstance(self.speeds, list | tuple) or not self.speeds:
            raise ValueError("filter.speeds is not a list of speeds")
        for speed in self.speeds:
            _number("filter.speeds", speed)


@dataclass(frozen=True)
class RunSettings:
    """Everything of runs.yaml.

    Example:
        settings = RunSettings.read("configs/joints/mobility/calibration/runs.yaml")
        settings.sweep.duty, settings.hold
    """

    hold: float
    retry_seconds: float
    record_folder: str
    signs: SignRun
    sweep: SweepRun
    zero: ZeroRun
    turn: TurnRun
    filter: FilterRun

    def __post_init__(self):
        _number("hold", self.hold)
        _number("retry_seconds", self.retry_seconds)
        if not isinstance(self.record_folder, str) or not self.record_folder:
            raise ValueError(f"record_folder {self.record_folder!r} is not a folder")

    @property
    def folder(self):
        """The record folder as a Path."""
        return Path(self.record_folder).expanduser()

    @classmethod
    def read(cls, path):
        """ValueError names the file and what is wrong in it."""
        blocks = {
            "signs": SignRun,
            "sweep": SweepRun,
            "zero": ZeroRun,
            "turn": TurnRun,
            "filter": FilterRun,
        }
        try:
            tree = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
            values = dict(tree.get("runs") or {})
            wrong = set(values) ^ ({"hold", "retry_seconds", "record_folder"} | set(blocks))
            if wrong:
                raise ValueError(f"missing or unknown in runs: {', '.join(sorted(wrong))}")
            for name, block in blocks.items():
                values[name] = block.of(name, values[name])
            return cls(**values)
        except (ValueError, TypeError, yaml.YAMLError) as error:
            raise ValueError(f"{path}: {error}") from error
