"""The wheel angle and speed from the drive's quadrature counts."""

import math
from dataclasses import dataclass, field

from rover_joints.common.count_unwrap import CountUnwrap, CountUnwrapSettings
from rover_joints.common.rate_window import RateWindow
from rover_joints.wheels.drive.speed_average import SpeedAverage, SpeedAverageSettings


@dataclass(frozen=True)
class DriveCounterSettings:
    """Counts per wheel turn, the speed window, the counter and the average of the speed."""

    ticks_per_rev: float = 10562.0  # counts per wheel turn, wheels.yaml drive_counts_per_turn
    rate_window: float = 0.04  # s: one count per 40 ms is 0.0149 rad/s
    counts_range: float = 65536.0
    max_gap: float = 3.0
    average: SpeedAverageSettings = field(default_factory=SpeedAverageSettings)


@dataclass(frozen=True)
class DriveEstimate:
    """The wheel angle (rad, 0 at the first count) and speed (rad/s, None before two samples)."""

    angle: float
    speed: float | None


class DriveCounter:
    """Counts into a wheel angle and a speed over `rate_window` of board time, then averaged.

    The angle is never averaged, so no distance is lost.

    Example:
        >>> drive = DriveCounter(DriveCounterSettings())
        >>> drive.update(65530, 0.0).speed, round(drive.update(82, 0.010).speed, 3)
        (None, 5.235)
    """

    def __init__(self, settings):
        self._settings = settings
        self._counts = CountUnwrap(CountUnwrapSettings(settings.counts_range, settings.max_gap))
        self._rate = RateWindow(settings.rate_window)
        self._average = SpeedAverage(settings.average)

    def configure(self, settings):
        """A new speed window, average and counts per turn while it runs; the count stays. The
        speed starts again when the counts per turn change, as the angles before no longer fit."""
        if settings.ticks_per_rev != self._settings.ticks_per_rev:
            self._rate.clear()
            self._average.clear()
        self._settings = settings
        self._rate.window = settings.rate_window
        self._average.configure(settings.average)

    def update(self, count, t, taken_out=0.0):
        """A raw count at sample time `t` (s). `taken_out`: counts of the continuous count that
        did not come from the wheel turning, as the steering's through the gears."""
        counts = self._counts.update(count, t) - taken_out
        angle = counts * 2.0 * math.pi / self._settings.ticks_per_rev
        if self._counts.restarted:
            self._rate.clear()
        speed = self._rate.add(t, angle)
        if speed is None:
            self._average.clear()
            return DriveEstimate(angle, None)
        return DriveEstimate(angle, self._average.update(speed, t))
