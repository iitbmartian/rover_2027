"""A free running counter made into one continuous count."""

from dataclasses import dataclass


@dataclass(frozen=True)
class CountUnwrapSettings:
    """Counter range and the longest gap between two frames whose step can be told."""

    counts_range: float = 65536.0  # the counter wraps at this value
    max_gap: float = 3.0  # s; a step over a gap this long could alias, so it is not added


class CountUnwrap:
    """Adds the shortest signed step between two counts, modulo the range.

    The step is right while the true change between two frames stays under half the range:
    32768 counts is 3.68 s of the drive at its no load speed and 7.83 s of the steering. A gap
    longer than `max_gap` adds no step, `restarted` says so, and the count goes on from there.
    Never reduce the count modulo counts per turn: 65536 is no multiple of 16128.

    Example:
        >>> counts = CountUnwrap(CountUnwrapSettings())
        >>> counts.update(65530, 0.0), counts.update(82, 0.01)
        (0.0, 88.0)
    """

    def __init__(self, settings):
        self._settings = settings
        self.restarted = False  # the last update added no step because of a gap
        self._raw = None
        self._time = None
        self._total = 0.0

    def clear(self):
        """Forget the count; the next count is the zero."""
        self._raw = None
        self._time = None
        self._total = 0.0
        self.restarted = False

    def update(self, count, t):
        """Take a raw count at time `t` (s); the continuous count, 0 at the first one."""
        self.restarted = False
        if self._raw is not None:
            if 0.0 <= t - self._time <= self._settings.max_gap:
                self._total += self._step(count)
            else:
                self.restarted = True
        self._raw = count
        self._time = t
        return self._total

    def _step(self, count):
        full = self._settings.counts_range
        step = (count - self._raw) % full
        return step - full if step > full / 2 else step
