"""The wheel angle and speed from the drive's quadrature counts."""

import math
from dataclasses import dataclass

from rover_drive_control.estimation.count_unwrap import CountUnwrap, CountUnwrapSettings
from rover_drive_control.estimation.rate_window import RateWindow


@dataclass(frozen=True)
class DriveCounterSettings:
    """Counts per wheel turn, the speed window and the counter."""

    ticks_per_rev: float = 10562.0  # rover_motors.yaml encoders.drive_ticks_per_rev
    rate_window: float = 0.04  # s: one count per 40 ms is 0.0149 rad/s
    counts_range: float = 65536.0
    max_gap: float = 3.0


@dataclass(frozen=True)
class DriveEstimate:
    """The wheel angle (rad, 0 at the first count) and speed (rad/s, None before two samples)."""

    angle: float
    speed: float | None


class DriveCounter:
    """Counts into a wheel angle and a speed over `rate_window` of board time.

    Example:
        >>> drive = DriveCounter(DriveCounterSettings())
        >>> drive.update(65530, 0.0).speed, round(drive.update(82, 0.010).speed, 3)
        (None, 5.235)
    """

    def __init__(self, settings):
        self._settings = settings
        self._counts = CountUnwrap(CountUnwrapSettings(settings.counts_range, settings.max_gap))
        self._rate = RateWindow(settings.rate_window)

    def configure(self, settings):
        """A new speed window and counts per turn while the counter runs; the count stays."""
        self._settings = settings
        self._rate.window = settings.rate_window

    def update(self, count, t):
        """A raw count at sample time `t` (s)."""
        angle = self._counts.update(count, t) * 2.0 * math.pi / self._settings.ticks_per_rev
        if self._counts.restarted:
            self._rate.clear()
        return DriveEstimate(angle, self._rate.add(t, angle))
