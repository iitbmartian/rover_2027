"""The error of a magnetic encoder that repeats with every turn, as two harmonics."""

import math
from dataclasses import astuple, dataclass

MAGNET_COUNTS = 4096


@dataclass(frozen=True)
class HarmonicCorrection:
    """error(raw) = a1 cos(raw) + b1 sin(raw) + a2 cos(2 raw) + b2 sin(2 raw), in AS5600 counts.

    raw is the reading of the sensor, before any sign or zero. The default corrects nothing.

    Example:
        correction = HarmonicCorrection(a1=40.0)
        correction.apply(2048, still=0)  # 2128.0: the error at 0 counts as none
    """

    a1: float = 0.0
    b1: float = 0.0
    a2: float = 0.0
    b2: float = 0.0

    def at(self, raw):
        """Counts the sensor reads too much at this reading."""
        angle = raw * 2.0 * math.pi / MAGNET_COUNTS
        first = self.a1 * math.cos(angle) + self.b1 * math.sin(angle)
        return first + self.a2 * math.cos(2.0 * angle) + self.b2 * math.sin(2.0 * angle)

    def apply(self, raw, still):
        """The corrected reading. The reading `still` stays as it is, so a zero keeps its place."""
        if not any(astuple(self)):
            return raw
        return raw - self.at(raw) + self.at(still)
