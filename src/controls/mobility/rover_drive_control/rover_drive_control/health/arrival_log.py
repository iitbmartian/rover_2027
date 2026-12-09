"""When each stream last arrived and how often. No ROS: times are seconds on one clock."""

import math
from collections import deque


class ArrivalLog:
    """The arrival times of named streams, kept for `window` seconds, for their age and rate.

    A key is any name, such as a joint (`fl_drive`) or a topic role (`cmd_vel`). The caller reads
    the clock, so a test passes the times it likes.

    Example:
        >>> log = ArrivalLog(window=2.0)
        >>> log.note("fl_drive", 1.0), log.note("fl_drive", 1.5)
        (None, None)
        >>> log.age("fl_drive", 1.75)
        0.25
        >>> log.rate("fl_drive", 3.2)  # only the arrival at 1.5 is left in the 2 s window
        0.0
    """

    def __init__(self, window):
        self._window = window  # s
        self._times = {}  # key -> deque of arrival times, oldest first

    def note(self, key, now):
        """Record an arrival of `key` at `now`. A clock that jumped back forgets the old ones."""
        times = self._times.setdefault(key, deque())
        if times and now < times[-1]:
            times.clear()
        times.append(now)
        while times[0] < now - self._window:
            times.popleft()

    def seen(self, key):
        """True once `key` arrived at least once."""
        return key in self._times

    def age(self, key, now):
        """Seconds since the last arrival. Infinite for one that never came, or one dated after
        `now`."""
        times = self._times.get(key)
        if not times or now < times[-1]:
            return math.inf
        return now - times[-1]

    def rate(self, key, now):
        """Arrivals per second over the window, 0.0 with fewer than two inside it."""
        recent = [t for t in self._times.get(key, ()) if now - self._window <= t <= now]
        if len(recent) < 2 or now <= recent[0]:
            return 0.0
        return (len(recent) - 1) / (now - recent[0])
