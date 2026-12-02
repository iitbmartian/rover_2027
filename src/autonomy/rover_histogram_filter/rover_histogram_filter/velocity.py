"""The velocity of the rover from the sensors that give one, each value weighted by its variance.

This is the input of the histogram filter's prediction, the part the EKF plays with its velocity
states. A sensor that has not spoken for `timeout` seconds is left out. No ROS here.
"""

from dataclasses import dataclass

import numpy as np

AXES = ("vx", "vy", "vyaw")
MIN_VARIANCE = 1e-9


@dataclass(frozen=True)
class Velocity:
    vx: float
    vy: float
    vyaw: float
    var_xy: float  # mean of the variances of vx and vy
    var_yaw: float
    sources: int  # how many sensors were fresh


class VelocityFusion:
    def __init__(self, timeout=0.5, variance_floor=1e-4):
        if timeout <= 0.0 or variance_floor < 0.0:
            raise ValueError("timeout must be above 0 and variance_floor not below 0")
        self.timeout = timeout
        self.variance_floor = variance_floor  # four wheels are not four independent sensors
        self.latest = {}  # sensor -> (time, {axis: (value, variance)})

    def update(self, sensor, stamp, values, default_variance):
        """Store the newest `values` {axis: (value, variance)} of a sensor.

        A value that is not finite is dropped, a variance that is not finite or not above 0 is
        replaced by `default_variance`. Returns False when nothing was kept.
        """
        kept = {}
        for axis, (value, variance) in values.items():
            if axis not in AXES or not np.isfinite(value):
                continue
            usable = np.isfinite(variance) and variance > 0.0
            kept[axis] = (float(value), float(variance if usable else default_variance))
        if not kept or not np.isfinite(stamp):
            return False
        self.latest[sensor] = (stamp, kept)
        return True

    def fused(self, now):
        """The Velocity at `now`. Without a fresh sensor the rover is taken as standing."""
        total = {a: [0.0, 0.0] for a in AXES}  # sum of value / variance, sum of 1 / variance
        fresh = 0
        for stamp, values in self.latest.values():
            if not -self.timeout <= now - stamp <= self.timeout:
                continue
            fresh += 1
            for axis, (value, variance) in values.items():
                weight = 1.0 / max(variance, MIN_VARIANCE)
                total[axis][0] += value * weight
                total[axis][1] += weight

        def axis(name):
            numerator, weight = total[name]
            if weight == 0.0:
                return 0.0, 0.0
            return numerator / weight, max(1.0 / weight, self.variance_floor)

        (vx, var_x), (vy, var_y), (vyaw, var_yaw) = axis("vx"), axis("vy"), axis("vyaw")
        return Velocity(vx, vy, vyaw, 0.5 * (var_x + var_y), var_yaw, fresh)
