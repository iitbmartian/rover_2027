"""Whether a steering motor that is driven has reached its end."""

import math

from rover_joints.calibration.samples.sample_recorder import COUNT_RANGE


class EndOfTravel:
    """A motor that turned less than `counts` quadrature counts in `seconds` is at its end or stuck.

    Example:
        end = EndOfTravel(seconds=1.0, counts=60)
        end.take(t, encoder)  # every sample of the run, t in s
        end.reached
    """

    def __init__(self, seconds, counts):
        self._seconds, self._counts = seconds, counts
        self._since = None  # when the motor was last seen to turn
        self._from = 0.0  # the count then
        self.reached = False

    def take(self, t, encoder):
        """One sample. A count the board did not send is skipped."""
        if not math.isfinite(encoder):
            return
        half = COUNT_RANGE / 2
        moved = 0.0 if self._since is None else (encoder - self._from + half) % COUNT_RANGE - half
        if self._since is None or abs(moved) >= self._counts:
            self._since, self._from = t, encoder
        self.reached = t - self._since >= self._seconds
