import math


class SquareStick:
    """Stretches a round stick into a square, so a full diagonal is full on both axes, as two keys
    held together are. A round stick gives about 0.7 on each axis at a full diagonal.

    Example:
        >>> SquareStick.pair(0.7071, 0.7071)
        (1.0, 1.0)
        >>> SquareStick.pair(0.5, 0.0)
        (0.5, 0.0)
    """

    @staticmethod
    def pair(x, y):
        """(x, y) stretched along its own direction, each kept in [-1, 1]."""
        big = max(abs(x), abs(y))
        if big == 0.0:
            return x, y
        stretch = math.hypot(x, y) / big
        return tuple(max(-1.0, min(1.0, v * stretch)) for v in (x, y))

    @classmethod
    def drive(cls, vx, vy, wz):
        """The drive axes of one stick: forward squared with each of the two sideways uses."""
        forward, side = cls.pair(vx, vy)
        _, turn = cls.pair(vx, wz)
        return forward, side, turn
