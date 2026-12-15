"""A limit with a warn level, an error level and a margin to clear. Plain Python, no ROS."""

import math
from dataclasses import dataclass

from rover_health.rules.verdict import ERROR, OK, WARN


@dataclass(frozen=True)
class LimitBand:
    """Where a reading warns and errors, and how far back it must come to clear.

    `low` says that a value under the limit is bad (a voltage), otherwise over it is. A value
    equal to a limit is not a breach. Without `error` the band only warns.

    Example:
        >>> LimitBand(warn=45.0, error=60.0, margin=3.0).warn
        45.0
    """

    warn: float
    error: float | None = None
    margin: float = 0.0  # in the unit of the reading
    low: bool = False

    def __post_init__(self):
        numbers = [self.warn, self.margin] + ([self.error] if self.error is not None else [])
        if not all(math.isfinite(n) for n in numbers) or self.margin < 0:
            raise ValueError(f"band {self}: limits must be finite and the margin not negative")
        if self.error is not None:
            worse = self.error < self.warn if self.low else self.error > self.warn
            if not worse:
                raise ValueError(f"band {self}: the error limit must be worse than the warn limit")

    @classmethod
    def read(cls, read, name, low=False, has_error=True):
        """A band from parameters called <name>.warn, <name>.error and <name>.margin.

        read: a function that gives the value of a parameter by name.
        """
        error = float(read(f"{name}.error")) if has_error else None
        return cls(float(read(f"{name}.warn")), error, float(read(f"{name}.margin")), low)

    def beyond(self, value, limit, margin=0.0):
        """True when value is past `limit` by more than `margin`, toward the bad side."""
        return value < limit - margin if self.low else value > limit + margin

    def limit_of(self, level):
        """The limit of a level: error or warn."""
        return self.error if level == ERROR else self.warn


class BandJudge:
    """Judges a reading against a band and remembers the level, so it clears past the margin.

    A worse level is taken at once. A better one only when the value has come back past the limit
    of the level it leaves by the margin. A value that is not a number gives None and keeps the
    level.

    Example:
        >>> judge = BandJudge(LimitBand(warn=45.0, margin=3.0))
        >>> [judge.judge(v) for v in (50.0, 44.0, 41.0)]
        ['warn', 'warn', 'ok']
    """

    def __init__(self, band):
        self._band = band
        self._level = OK

    def judge(self, value):
        """The level for value: ok, warn or error. None when value is not a number."""
        if math.isnan(value):
            return None
        band = self._band
        if band.error is not None and band.beyond(value, band.error):
            raw = ERROR
        elif band.beyond(value, band.warn):
            raw = WARN
        else:
            raw = OK
        order = (OK, WARN, ERROR)
        if order.index(raw) >= order.index(self._level):
            self._level = raw
            return self._level
        while self._level != OK:
            if band.beyond(value, band.limit_of(self._level), -band.margin):  # not yet clear
                break
            self._level = WARN if self._level == ERROR else OK
        return self._level
