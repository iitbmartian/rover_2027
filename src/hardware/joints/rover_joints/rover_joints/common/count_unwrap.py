"""A free running counter made into one continuous count."""

from dataclasses import dataclass


@dataclass(frozen=True)
class CountUnwrapSettings:
    """Counter range, the longest gap between two frames whose step can be told, and the most counts
    a motor can make in a gap: max_rate * gap + max_step."""

    counts_range: float = 65536.0  # the counter wraps at this value
    max_gap: float = 3.0  # s; a step over a gap this long could alias, so it is not added
    max_rate: float = 13000.0  # counts/s, 1.5 times the drive at its no load speed
    max_step: float = 1000.0  # counts on top, for the jitter of the sample times


class CountUnwrap:
    """Adds the shortest signed step between two counts, modulo the range.

    The step is right while the true change between two frames stays under half the range:
    32768 counts is 3.68 s of the drive at its no load speed and 7.83 s of the steering. A gap
    longer than `max_gap` adds no step, `restarted` says so, and the count goes on from there. So
    does a step no motor can make: a board that restarts counts from 0 again.
    Never reduce the count modulo counts per turn: 65536 is no multiple of 16128.

    Example:
        >>> counts = CountUnwrap(CountUnwrapSettings())
        >>> counts.update(65530, 0.0), counts.update(82, 0.01)
        (0.0, 88.0)
    """

    def __init__(self, settings):
        self._settings = settings
        self.restarted = False  # the last update added no step: a gap or a counter that restarted
        self._skip = False  # the next count belongs to a counter that started again
        self._raw = None
        self._time = None
        self._total = 0.0

    def clear(self):
        """Forget the count; the next count is the zero."""
        self._raw = None
        self._time = None
        self._total = 0.0
        self.restarted = self._skip = False

    def counter_restarted(self):
        """The board's counter starts again: the next count adds no step, the total stays."""
        self._skip = True

    def update(self, count, t):
        """Take a raw count at time `t` (s); the continuous count, 0 at the first one."""
        self.restarted = False
        if self._raw is not None:
            step, gap = self._step(count), t - self._time
            if not self._skip and self._possible(step, gap):
                self._total += step
            else:
                self.restarted = True
        self._skip = False
        self._raw = count
        self._time = t
        return self._total

    def _possible(self, step, gap):
        limits = self._settings
        return 0.0 <= gap <= limits.max_gap and abs(step) <= limits.max_rate * gap + limits.max_step

    def _step(self, count):
        full = self._settings.counts_range
        step = (count - self._raw) % full
        return step - full if step > full / 2 else step
