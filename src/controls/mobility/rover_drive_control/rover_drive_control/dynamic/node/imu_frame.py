"""The IMU's axes turned into the rover's (base_link: x forward, y left, z up)."""


class ImuFrame:
    """A fixed rotation, from the quaternion of the transform base_link <- imu frame.

    Example:
        >>> ImuFrame.from_quaternion(0.0, 0.0, 0.0, 1.0).rotate((1.0, 2.0, 3.0))
        (1.0, 2.0, 3.0)
    """

    def __init__(self, rows):
        self.rows = rows

    @staticmethod
    def from_quaternion(x, y, z, w):
        n = (x * x + y * y + z * z + w * w) ** 0.5
        x, y, z, w = x / n, y / n, z / n, w / n
        return ImuFrame(
            (
                (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
                (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
                (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
            )
        )

    def rotate(self, v):
        return tuple(r[0] * v[0] + r[1] * v[1] + r[2] * v[2] for r in self.rows)
