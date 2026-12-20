"""A steering angle that goes on past half a turn and never keeps a wrong turn."""

import math

TURN = 2.0 * math.pi
# rad, 200 deg: past the end stops, which stand within 150 deg of straight on every wheel
FARTHEST = math.radians(200.0)


class ContinuousAngle:
    """Makes the filter's angle (-pi..pi) continuous: after the first one, each angle is the
    representation nearest to the one before, so a wheel turning on through 180 deg reads 190 deg,
    not -170 deg. The first angle after `restart` stays in -pi..pi.

    A wheel whose board was silent goes on from the angle before. A wrong reading or a long dropout
    can make that the wrong turn, so an angle past FARTHEST, where no wheel can stand, is taken back
    by whole turns. The first angle after the start of the node is within half a turn of the front.

    A wrong magnet zero puts the jump of the filter's angle inside the wheel's real travel; a loop
    that sees the sign flip drives the wheel into its limit switch.

    Example:
        >>> angle = ContinuousAngle()
        >>> [round(angle.update(a), 2) for a in (3.0, -3.0, -2.9)]
        [3.0, 3.28, 3.38]
    """

    def __init__(self):
        self._last = None

    def restart(self):
        """The next angle starts again in -pi..pi: a new calibration."""
        self._last = None

    def update(self, angle):
        """The angle nearest to the one before, in rad."""
        if self._last is not None:
            angle = self._last + (angle - self._last + math.pi) % TURN - math.pi
            if abs(angle) > FARTHEST:
                angle = (angle + math.pi) % TURN - math.pi
        self._last = angle
        return angle
