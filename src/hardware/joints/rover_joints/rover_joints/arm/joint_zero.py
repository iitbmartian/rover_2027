"""The turns of an ODrive's encoder as the angle of a joint. No ROS."""

import math

TWO_PI = 2.0 * math.pi


class JointZero:
    """Converts between encoder turns and joint radians, and knows whether the zero is set.

    Args:
        turns_per_turn: encoder turns for one turn of the joint: the gear ratio for the encoder on
            the motor, 1 for an encoder on the joint.
        sign: 1.0, or -1.0 when a positive motor command lowers the URDF angle.
        kept_turns: the encoder's turns at joint angle 0, for an encoder that keeps its place
            through a restart; None for one that does not, which needs `set` after every restart.

    Example:
        >>> zero = JointZero(turns_per_turn=100.0, sign=1.0)
        >>> zero.known, zero.angle(25.0)
        (False, nan)
        >>> zero.set(turns=25.0, angle=0.0)
        >>> round(zero.angle(50.0), 4), round(zero.turns(math.pi / 2), 4)
        (1.5708, 50.0)
    """

    def __init__(self, turns_per_turn, sign, kept_turns=None):
        self._scale = sign * turns_per_turn / TWO_PI  # turns per rad
        self._kept = kept_turns is not None
        self._offset = kept_turns if self._kept else None

    @property
    def known(self):
        """True while a turn count gives an angle."""
        return self._offset is not None

    @property
    def offset(self):
        """The encoder's turns at joint angle 0, NaN while unknown."""
        return self._offset if self.known else math.nan

    def set(self, turns, angle):
        """The joint stands at `angle` rad while its encoder says `turns`."""
        self._offset = turns - angle * self._scale

    def lost(self):
        """The encoder started again: its turns mean nothing, unless it keeps its place. True when
        a zero was lost by this."""
        had = self.known and not self._kept
        if had:
            self._offset = None
        return had

    def angle(self, turns):
        """rad at the joint, NaN without a zero."""
        return (turns - self._offset) / self._scale if self.known else math.nan

    def turns(self, angle):
        """Encoder turns at a joint angle, NaN without a zero."""
        return self._offset + angle * self._scale if self.known else math.nan

    def rate(self, turns_per_s):
        """rad/s at the joint."""
        return turns_per_s / self._scale

    def turn_rate(self, rad_per_s):
        """Encoder turn/s at a joint speed."""
        return rad_per_s * self._scale
