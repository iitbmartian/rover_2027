"""Small numeric helpers for commands that must change gradually. No ROS import."""

import math


def ramp(current, target, max_delta):
    """Move current toward target by at most max_delta, without overshooting.

    A target that is NaN or infinite is ignored. Clamping with min and max would turn a NaN into
    the positive limit, which is how a bad sample becomes a full-speed command.
    """
    if not math.isfinite(target):
        return current
    if target > current:
        return min(current + max_delta, target)
    return max(current - max_delta, target)


def angle_ramp(current, target, max_delta):
    """Move an angle toward another by at most max_delta, the short way round.

    Plain ramp() breaks on angles: going from 179 to -179 degrees is a 2 degree turn, not a 358
    degree one. The result is wrapped into (-pi, pi], so state carried between calls cannot wind
    up unbounded. A non-finite target is ignored.
    """
    if not math.isfinite(target):
        return current
    diff = (target - current + math.pi) % (2 * math.pi) - math.pi
    diff = max(-max_delta, min(max_delta, diff))
    return (current + diff + math.pi) % (2 * math.pi) - math.pi


def clamp(value, limit):
    """Limit value to plus or minus limit. The caller has already checked it is finite."""
    return max(-limit, min(limit, value))


class FirstOrderFilter:
    """One-pole low-pass filter. A time constant of zero or less passes the sample through."""

    def __init__(self, tau):
        self.tau = tau
        self.value = None

    def update(self, sample, dt):
        if self.tau <= 0.0:
            return sample
        alpha = dt / (self.tau + dt)
        previous = sample if self.value is None else self.value
        self.value = previous + alpha * (sample - previous)
        return self.value
