"""How well the Wi-Fi link to the power box ESP32 is doing: rate, loss and age. Plain Python."""

import math
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class LinkSettings:
    """How much history the link statistics keep.

    Example:
        >>> LinkSettings(window=60, rate_window=10.0).window
        60
    """

    window: int  # packets over which the loss is judged
    rate_window: float  # s over which the packet rate is judged

    def __post_init__(self):
        if not (self.window > 0 and self.rate_window > 0 and math.isfinite(self.rate_window)):
            raise ValueError(
                "window and rate_window must be above zero, "
                f"got {self.window} and {self.rate_window}"
            )


class LinkStats:
    """Packet rate, loss and age, from the sequence numbers and arrival times of the packets.

    The loss is the share of lost packets among the latest `window` packets, counted from gaps in
    the sequence. A duplicate sequence counts for nothing. A lower sequence means the ESP32
    restarted: the loss history is cleared and `restarts` grows. The caller passes the time in s,
    so tests need no clock.

    Example:
        >>> link = LinkStats(LinkSettings(window=10, rate_window=5.0))
        >>> for second, sequence in enumerate([1, 2, 5]):
        ...     link.take(sequence, float(second))
        >>> link.loss
        0.4
        >>> link.age(4.5)
        2.5
    """

    def __init__(self, settings):
        self._settings = settings
        self._outcomes = deque(maxlen=settings.window)  # True arrived, False was lost
        self._times = deque()  # s, of the packets inside the rate window
        self._last_sequence = None
        self._last_time = None
        self._restarts = 0

    @property
    def loss(self):
        """Share of the latest packets that never arrived, 0 to 1. 0 before any packet."""
        if not self._outcomes:
            return 0.0
        return self._outcomes.count(False) / len(self._outcomes)

    @property
    def restarts(self):
        """How many times the sequence went back, which is how often the ESP32 restarted."""
        return self._restarts

    def take(self, sequence, now):
        """Note a packet with this sequence that arrived at time `now`, in s."""
        last = self._last_sequence
        self._last_time = now
        if sequence == last:
            return
        if last is not None and sequence < last:
            self._restarts += 1
            self._outcomes.clear()
        elif last is not None:
            lost = min(sequence - last - 1, self._settings.window)
            self._outcomes.extend([False] * lost)
        self._outcomes.append(True)
        self._last_sequence = sequence
        window = self._settings.rate_window
        while self._times and now - self._times[0] >= window:
            self._times.popleft()
        self._times.append(now)

    def rate(self, now):
        """Packets per s over the rate window that ends at `now`."""
        window = self._settings.rate_window
        return sum(1 for time in self._times if now - time < window) / window

    def age(self, now):
        """Seconds since the last packet, infinite before the first."""
        if self._last_time is None:
            return math.inf
        return max(0.0, now - self._last_time)
