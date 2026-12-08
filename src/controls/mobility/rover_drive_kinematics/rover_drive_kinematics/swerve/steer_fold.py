"""Which way a wheel should point for a wanted direction, within the steer limit."""

import math

from rover_drive_kinematics.angles.wrap import Angles


class SteerFold:
    """Steering angle choice and clamp. Holds no state.

    Example:
        >>> SteerFold.within(2.0, 1.5)
        1.5
    """

    @staticmethod
    def within(value, limit):
        """value held within [-limit, limit]."""
        return max(-limit, min(limit, value))

    @staticmethod
    def fold(raw, current, limit):
        """raw or its reverse: reachable within the steer limit and closest to current."""
        best, best_cost = None, None
        for candidate in (raw, raw + math.pi, raw - math.pi):
            near = current + Angles.wrap(candidate - current)
            for angle in (near, near + 2 * math.pi, near - 2 * math.pi):
                cost = abs(angle - current)
                if abs(angle) > limit + 1e-9:
                    cost += 10.0  # out of reach, only if nothing else is
                if best_cost is None or cost < best_cost:
                    best, best_cost = angle, cost
        return SteerFold.within(best, limit)
