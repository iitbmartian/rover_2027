"""The mean of the last few readings, to smooth a noisy value. Plain Python."""

import math
from collections import deque


class MovingAverage:
    """The mean of the last `count` finite readings; NaN until one came. 1 passes readings through.

    Example:
        >>> average = MovingAverage(2)
        >>> average.take(2.0), average.take(4.0), average.take(8.0)
        (2.0, 3.0, 6.0)
    """

    def __init__(self, count):
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise ValueError(f"count must be a whole number of 1 or more, got {count!r}")
        self._readings = deque(maxlen=count)

    def take(self, value):
        """Add a reading and give the mean of the last `count`."""
        if math.isfinite(value):
            self._readings.append(value)
        if not self._readings:
            return math.nan
        return sum(self._readings) / len(self._readings)
