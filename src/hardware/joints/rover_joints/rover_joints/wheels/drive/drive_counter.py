"""The wheel angle and speed from the drive's quadrature counts."""

import math
from dataclasses import dataclass, field

from rover_joints.common.count_unwrap import CountUnwrap, CountUnwrapSettings
from rover_joints.wheels.drive.speed_average import SpeedAverage, SpeedAverageSettings


@dataclass(frozen=True)
class DriveCounterSettings:
    """Counts per wheel turn, the counter and the average of the speed."""

    ticks_per_rev: float = 10562.0  # counts per wheel turn, wheels.yaml drive_counts_per_turn
    counts_range: float = 65536.0
    max_gap: float = 3.0
    average: SpeedAverageSettings = field(default_factory=SpeedAverageSettings)


@dataclass(frozen=True)
class DriveEstimate:
    """The wheel angle (rad, 0 at the first count) and speed (rad/s, None before two samples)."""

    angle: float
    speed: float | None


class DriveCounter:
    """Counts into a wheel angle and an averaged speed.

    The speed of a reading is the step from the reading before, taken over the wrap of the counter,
    per board time that passed. Then it is averaged. The angle is never averaged, so no distance is
    lost.

    Example:
        >>> drive = DriveCounter(DriveCounterSettings())
        >>> drive.update(65530, 0.0).speed, round(drive.update(82, 0.010).speed, 3)
        (None, 5.235)
    """

    def __init__(self, settings):
        self._settings = settings
        self._counts = CountUnwrap(CountUnwrapSettings(settings.counts_range, settings.max_gap))
        self._last = None  # (t, angle) of the reading before
        self._average = SpeedAverage(settings.average)

    def configure(self, settings):
        """A new average and counts per turn while it runs; the count stays. The
        speed starts again when the counts per turn change, as the angles before no longer fit."""
        if settings.ticks_per_rev != self._settings.ticks_per_rev:
            self._last = None
            self._average.clear()
        self._settings = settings
        self._average.configure(settings.average)

    def counter_restarted(self):
        """The board's counter starts again from 0: the wheel did not turn back."""
        self._counts.counter_restarted()

    def update(self, count, t, taken_out=0.0):
        """A raw count at sample time `t` (s). `taken_out`: counts of the continuous count that
        did not come from the wheel turning, as the steering's through the gears."""
        counts = self._counts.update(count, t) - taken_out
        angle = counts * 2.0 * math.pi / self._settings.ticks_per_rev
        before, self._last = self._last, (t, angle)
        if before is None or self._counts.restarted or t <= before[0]:
            self._average.clear()
            return DriveEstimate(angle, None)
        speed = (angle - before[1]) / (t - before[0])
        return DriveEstimate(angle, self._average.update(speed, t))
