"""The histogram filter with its velocity input and counters, what a node would otherwise hold.

Time is passed in. Velocity sensors, GPS and yaw arrive as messages come, step() moves the belief
forward to a time. No ROS here.
"""

import math
from dataclasses import dataclass

import numpy as np

from rover_histogram_filter.grid import GridSettings, HistogramFilter, wrap
from rover_histogram_filter.velocity import VelocityFusion

TINY = 1e-6  # variance given in the covariance to what the filter does not estimate


@dataclass(frozen=True)
class State:
    x: float
    y: float
    yaw: float
    roll: float
    pitch: float
    velocity: tuple  # vx, vy, vyaw in the body frame
    pose_covariance: np.ndarray  # 3 x 3, x y yaw
    velocity_variance: tuple  # of vx and vy, of vyaw


class Localizer:
    def __init__(self, grid, fusion, max_dt=0.5, yaw_absolute=False, default_yaw_variance=0.05):
        self.grid, self.fusion = grid, fusion
        self.max_dt = max_dt
        self.yaw_absolute = yaw_absolute
        self.default_yaw_variance = default_yaw_variance
        self.time = None
        self.roll = self.pitch = 0.0
        self.last_velocity = None
        self.last_correction = None
        self.long_gaps = 0
        self.refused = 0

    def velocity(self, sensor, stamp, values, default_variance):
        return self.fusion.update(sensor, stamp, values, default_variance)

    def attitude(self, roll, pitch, yaw, yaw_variance, stamp):
        """The tilt of the IMU. Its yaw corrects the belief only when yaw_absolute is on."""
        if not np.all(np.isfinite([roll, pitch])):
            self.refused += 1
            return False
        self.roll, self.pitch = float(roll), float(pitch)
        if not self.yaw_absolute:
            return True
        variance = yaw_variance if yaw_variance > 0.0 else self.default_yaw_variance
        done = self.grid.correct_yaw(yaw, variance)
        self._corrected(done, stamp)
        return done

    def gps(self, stamp, x, y, var_x, var_y, default_variance):
        """A position fix. Returns False when it was not usable."""
        var_x = var_x if np.isfinite(var_x) and var_x > 0.0 else default_variance
        var_y = var_y if np.isfinite(var_y) and var_y > 0.0 else default_variance
        done = self.grid.correct_position(x, y, var_x, var_y)
        self._corrected(done, stamp)
        return done

    def _corrected(self, done, stamp):
        if done:
            self.last_correction = stamp
        else:
            self.refused += 1

    def step(self, now):
        """Move the belief to `now` with the fused velocity. False if nothing was predicted."""
        if not math.isfinite(now):
            return False
        if self.time is None:
            self.time = now
            return False
        dt = now - self.time
        if dt <= 0.0:
            return False
        self.time = now
        if dt > self.max_dt:
            self.long_gaps += 1  # a pause of the process, the velocity of it is not known
            return False
        v = self.fusion.fused(now)
        self.last_velocity = v
        return self.grid.predict(v.vx, v.vy, v.vyaw, dt, v.var_xy, v.var_yaw)

    def state(self):
        x, y, yaw, _ = self.grid.mean()
        v = self.last_velocity
        velocity = (v.vx, v.vy, v.vyaw) if v else (0.0, 0.0, 0.0)
        variance = (v.var_xy, v.var_yaw) if v else (0.0, 0.0)
        return State(
            x,
            y,
            float(wrap(yaw)),
            self.roll,
            self.pitch,
            velocity,
            self.grid.covariance(),
            variance,
        )

    def report(self, now=None):
        g = self.grid
        age = None if self.last_correction is None or now is None else now - self.last_correction
        return {
            "corrections": g.corrections,
            "dead_reckoning": g.corrections == 0,
            "seconds_since_correction": age,
            "mass_lost": g.mass_lost,
            "resets": g.resets,
            "skipped_steps": g.skipped,
            "long_gaps": self.long_gaps,
            "refused": self.refused,
            "velocity_sources": self.last_velocity.sources if self.last_velocity else 0,
        }


def localizer_from(p):
    """The Localizer for the parameters `p` of the node (names as in settings.DEFAULTS)."""
    names = GridSettings.__dataclass_fields__
    grid = HistogramFilter(GridSettings(**{n: p[f"grid.{n}"] for n in names}))
    fusion = VelocityFusion(
        p["velocity.sensor_timeout"], p["velocity.variance_floor"], p["velocity.smoothing_time"]
    )
    return Localizer(
        grid,
        fusion,
        max_dt=p["velocity.max_dt"],
        yaw_absolute=p["use_imu"] and p["sources.imu.yaw_absolute"],
        default_yaw_variance=p["sources.imu.yaw_variance"],
    )
