"""The brake rule, with no ROS in it."""

from dataclasses import dataclass

REFUSED = "refused: released less than holdoff after the last request"


@dataclass(frozen=True)
class BrakeAnswer:
    """What the latch tells the one who asked: success, and a short message for a person."""

    success: bool
    message: str


class BrakeLatch:
    """Stops at once, releases only on a deliberate request.

    A release request releases only when the request before it is older than the hold-off: a release
    this soon after a press is a held key, a double click or the echo of an earlier release, so the
    stop stays on. Every request restarts the hold-off. Only a request releases.

    Example:
        >>> latch = BrakeLatch(0.7)
        >>> latch.request(True, now=0.0)
        True
        >>> latch.request(False, now=0.3), latch.request(False, now=2.0)
        (True, False)
    """

    def __init__(self, holdoff):
        self.holdoff = holdoff  # s
        self.engaged = False  # released at the start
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

    def ask(self, stop, now):
        """Apply a request like `request`, and answer it: a BrakeAnswer.

        A stop is always ok. A release is refused only when it was too early and the stop stays on.
        """
        engaged = self.request(stop, now)
        if stop:
            return BrakeAnswer(True, "stopped")
        if engaged:
            return BrakeAnswer(False, REFUSED)
        return BrakeAnswer(True, "released")
