"""Rate limits for speeds and angles."""

import math


def ramp(current, target, max_delta):
    """Move current toward target by at most max_delta."""
    if target > current:
        return min(current + max_delta, target)
    return max(current - max_delta, target)


def wrap(angle):
    """The same angle in [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def angle_step(current, target, max_delta):
    """Move an angle toward another by at most max_delta, the short way round, without wrapping.

    For a joint with hard limits, whose angle the caller keeps inside them.
    """
    return current + max(-max_delta, min(max_delta, wrap(target - current)))


def angle_ramp(current, target, max_delta):
    """Move an angle toward another by at most max_delta, the short way round.

    Going from 179 to -179 degrees is a 2 degree turn, not a 358 degree one. The result is wrapped,
    so state carried between calls cannot wind up.
    """
    return wrap(angle_step(current, target, max_delta))
