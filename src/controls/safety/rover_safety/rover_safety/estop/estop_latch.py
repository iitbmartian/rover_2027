"""The e-stop rule, with no ROS in it."""


class EstopLatch:
    """Stops at once, releases only on a deliberate request.

    A release request releases only when the request before it is older than the hold-off: a release
    this soon after a press is a held key, a double click or the echo of an earlier release, so the
    stop stays on. Every request restarts the hold-off. Only a request releases.

    Example:
        >>> latch = EstopLatch(0.7)
        >>> latch.request(True, now=0.0)
        True
        >>> latch.request(False, now=0.3), latch.request(False, now=2.0)
        (True, False)
    """

    def __init__(self, holdoff, stopped=False):
        self.holdoff = holdoff  # s
        self.engaged = stopped
        self._last = float("-inf")

    def request(self, stop, now):
        """Apply a request made at time `now` (s, steady clock). Return whether it is engaged."""
        held = now - self._last < self.holdoff
        self._last = now
        if stop:
            self.engaged = True
        elif not held:
            self.engaged = False
        return self.engaged
