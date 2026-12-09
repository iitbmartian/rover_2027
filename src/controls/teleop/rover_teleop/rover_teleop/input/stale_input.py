import math


class StaleInput:
    """Whether the last input is recent enough to act on, on a clock the caller chooses.

    The nodes pass wall time, so a person's input times out even when the node runs on /clock.

    Example:
        >>> stale = StaleInput(0.5)
        >>> stale.fresh(10.0)
        False
        >>> stale.heard(10.0)
        >>> stale.fresh(10.4)
        True
        >>> stale.fresh(10.6)
        False
    """

    def __init__(self, timeout):
        self.timeout = timeout  # s
        self._last = None  # s

    def heard(self, now):
        """Note an input at time `now`, in s."""
        self._last = now

    def fresh(self, now):
        """False before the first input, after the timeout, and for a time in the future."""
        if self._last is None:
            return False
        age = now - self._last
        return 0.0 <= age <= self.timeout and math.isfinite(age)

    def forget(self):
        """Count the input as lost, as at start."""
        self._last = None
