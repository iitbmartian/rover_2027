"""Three-vectors as tuples, for the IMU arithmetic of the dynamic mode."""

import math

G = 9.80665  # m/s^2, standard gravity


class Vector3:
    """Plain tuple arithmetic. Holds no state.

    Example:
        >>> Vector3.norm((3.0, 4.0, 0.0))
        5.0
    """

    @staticmethod
    def cross(a, b):
        return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    @staticmethod
    def norm(a):
        return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])

    @staticmethod
    def lag(old, new, a):
        """old moved by the fraction a towards new."""
        return tuple(o + a * (n - o) for o, n in zip(old, new, strict=True))

    @staticmethod
    def finite(*vectors):
        return all(math.isfinite(x) for v in vectors for x in v)
