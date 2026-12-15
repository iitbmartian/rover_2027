"""The readings of one assay run, kept in memory for the plot. A new run clears them."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class TubeReading:
    """One tube's concentration at one sample.

    stamp_s: the frame's stamp, s. value: NaN without a model.
    """

    stamp_s: float
    tube: str
    value: float


class ReadingHistory:
    """Every reading of the run, in the order it came, read back per tube sorted by stamp.

    Example:
        history = ReadingHistory()
        history.add(12.0, {"t1_bradford": 0.4})
        history.series("t1_bradford")  # ((12.0,), (0.4,))
    """

    def __init__(self):
        self._readings = []

    def add(self, stamp_s, values_by_tube):
        """Keep one sample: a value per tube, all at stamp_s."""
        for tube, value in values_by_tube.items():
            self._readings.append(TubeReading(float(stamp_s), tube, float(value)))

    def clear(self):
        """Forget every reading, for a new run."""
        self._readings = []

    def series(self, tube):
        """(stamps, values) of one tube, sorted by stamp. Empty tuples for an unknown tube."""
        mine = sorted((r for r in self._readings if r.tube == tube), key=lambda r: r.stamp_s)
        return tuple(r.stamp_s for r in mine), tuple(r.value for r in mine)

    @property
    def readings(self):
        """Every reading, in the order they were added."""
        return tuple(self._readings)

    @property
    def tubes(self):
        """The tubes, in the order they first came."""
        return tuple(dict.fromkeys(r.tube for r in self._readings))

    @property
    def is_empty(self):
        """True before the first sample."""
        return not self._readings

    @property
    def all_nan(self):
        """True when there are readings and none of them is a number (no model yet)."""
        return bool(self._readings) and all(math.isnan(r.value) for r in self._readings)
