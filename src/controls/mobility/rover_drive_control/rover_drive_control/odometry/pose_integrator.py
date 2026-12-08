"""Body motion integrated to a flat pose. No ROS."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose:
    """x, y in m and yaw in rad, in the odom frame.

    Example:
        >>> Pose().yaw
        0.0
    """

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


class PoseIntegrator:
    """Keeps the pose; a gap longer than max_gap is not integrated.

    Example:
        >>> odometry = PoseIntegrator(max_gap=0.5)
        >>> odometry.advance(1.0, 0.0, 0.0, 0.0).x, odometry.advance(1.0, 0.0, 0.0, 0.25).x
        (0.0, 0.25)
    """

    def __init__(self, max_gap):
        if not (math.isfinite(max_gap) and max_gap > 0.0):
            raise ValueError("parameter max_integration_gap must be above zero")
        self._max_gap = max_gap  # s
        self._pose = Pose()
        self._last = None  # s

    @property
    def pose(self):
        """The pose so far."""
        return self._pose

    def advance(self, vx, vy, wz, now):
        """Body velocity (m/s, rad/s) measured at `now` (s). Returns the new pose."""
        if self._last is not None:
            dt = now - self._last
            if 0.0 < dt < self._max_gap:
                p = self._pose
                c, s = math.cos(p.yaw), math.sin(p.yaw)
                self._pose = Pose(
                    p.x + (vx * c - vy * s) * dt, p.y + (vx * s + vy * c) * dt, p.yaw + wz * dt
                )
        self._last = now
        return self._pose
