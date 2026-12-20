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
        """Move an angle toward another by at most max_delta, by the plain difference.

        A steering joint has hard limits and a stop at each, so the way to a target is the way
        between the two angles, never round the back: a wheel at -90 deg with a target of +90 turns
        through 0, not through 180. The caller keeps both angles inside the limits.

        Example:
            >>> Angles.step(-1.5, 1.5, 0.1)
            -1.4
        """
        return current + max(-max_delta, min(max_delta, target - current))
