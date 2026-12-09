"""Angles in radians."""

import math


class Angles:
    """Angle arithmetic. Holds no state.

    Example:
        >>> Angles.wrap(0.0)
        0.0
    """

    @staticmethod
    def wrap(angle):
        """The same angle in [-pi, pi)."""
        return (angle + math.pi) % (2 * math.pi) - math.pi

    @staticmethod
    def step(current, target, max_delta):
        """Move an angle toward another by at most max_delta, the short way round, without wrapping.

        For a joint with hard limits, whose angle the caller keeps inside them.
        """
        return current + max(-max_delta, min(max_delta, Angles.wrap(target - current)))
