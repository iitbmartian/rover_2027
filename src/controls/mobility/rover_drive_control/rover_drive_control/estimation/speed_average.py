"""A running average of a speed that arrives at uneven times."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class SpeedAverageSettings:
    """new_weight: the share of a new speed, above 0 to 1, where 1 is no averaging.
    weight_period: s between two speeds that the share holds for."""

    new_weight: float = 1.0
    weight_period: float = 0.01


class SpeedAverage:
    """Keeps most of the last speed and adds a share of the new one, so one reading is no jerk.

    A speed that comes after two periods gets the share two speeds would have had, so lost frames
    do not slow the average down. With a share of 1/20 every 10 ms it shows 95% of a change after
    0.58 s. The input is a speed from unwrapped counts: an average cannot repair a wrap.

    Example:
        >>> speed = SpeedAverage(SpeedAverageSettings(new_weight=0.05))
        >>> speed.update(0.0, 0.00), round(speed.update(1.0, 0.01), 3)
        (0.0, 0.05)
    """

    def __init__(self, settings):
        self._settings = settings
        self.clear()

    def configure(self, settings):
        """A new share while it runs; the speed stays."""
        self._settings = settings

    def clear(self):
        """Forget the speed; the next one is taken whole."""
        self._speed = None
        self._time = None

    def update(self, speed, t):
        """Take a speed at time `t` (s); the average, None before the first finite speed."""
        if not math.isfinite(speed):
            return self._speed
        if self._speed is None:
            self._speed, self._time = speed, t
        elif t > self._time:
            periods = (t - self._time) / self._settings.weight_period
            kept = (1.0 - self._settings.new_weight) ** periods
            self._speed = kept * self._speed + (1.0 - kept) * speed
            self._time = t
        return self._speed
