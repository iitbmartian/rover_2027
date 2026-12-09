import math
from dataclasses import dataclass


@dataclass(frozen=True)
class AxisShaper:
    """Deadband with rescale, then expo. A value that is not finite is zero.

    Example:
        >>> AxisShaper(0.1, 0.0).shape(1.0)
        1.0
    """

    deadband: float  # part of full stick, below 1
    expo: float  # 0 linear, 1 cubic

    def shape(self, x):
        """The shaped stick value."""
        if not math.isfinite(x) or abs(x) < self.deadband:
            return 0.0
        x = math.copysign((min(1.0, abs(x)) - self.deadband) / (1.0 - self.deadband), x)
        return (1.0 - self.expo) * x + self.expo * x**3
