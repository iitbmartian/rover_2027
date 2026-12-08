"""The rate of a value over a short window of samples. No ROS."""

from collections import deque


class RateWindow:
    """Change of a value over at least `window` seconds, per second.

    Example:
        >>> rate = RateWindow(0.04)
        >>> rate.add(0.0, 0.0), rate.add(0.02, 0.01), rate.add(0.04, 0.02)
        (None, 0.5, 0.5)
    """

    def __init__(self, window):
        self.window = window
        self._samples = deque()  # (t, value)

    def clear(self):
        """Forget the samples, after a gap."""
        self._samples.clear()

    def add(self, t, value):
        """Take a sample; the rate, or None until there are two."""
        if self._samples and t <= self._samples[-1][0]:
            self.clear()  # the clock jumped back
        self._samples.append((t, value))
        # keep one sample at least a window old (1e-9: float stamps)
        while len(self._samples) > 2 and t - self._samples[1][0] >= self.window - 1e-9:
            self._samples.popleft()
        first_t, first = self._samples[0]
        return None if t <= first_t else (value - first) / (t - first_t)
