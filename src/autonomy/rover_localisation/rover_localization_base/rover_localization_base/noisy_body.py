"""The body velocity the four wheels show, with the test noise of the wheels added. No ROS here.

With wheel_input wheel_odometry the filters read one body velocity, so the noise of noisy_wheels is
put on the wheel readings before the same least squares fit that the drive stack uses
(rover_drive_kinematics BodyFit). The variance it reports follows from the same noise.
"""

import math
import random

import numpy as np
from rover_drive_kinematics.forward.body_fit import BodyFit


class NoisyBodyFit:
    """Fit the body motion to wheel readings that carry the noise of wheels.noise.

    Example:
        fit = NoisyBodyFit(geometry, mean=0.0, speed_stddev=3.3367, steer_stddev=0.0, seed=1)
        (vx, vy, omega), variance = fit.solve(angles, wheel_speeds)
    """

    def __init__(self, geometry, mean, speed_stddev, steer_stddev, floor, seed=None):
        """mean and speed_stddev in rad/s, steer_stddev in rad, floor: (vx, vy, omega) variance."""
        for name, value in (("speed_stddev", speed_stddev), ("steer_stddev", steer_stddev)):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be a number, not negative, got {value!r}")
        if len(floor) != 3 or any(not math.isfinite(v) or v < 0.0 for v in floor):
            raise ValueError("floor needs three numbers, not negative: vx, vy, omega")
        self.geometry = geometry
        self.mean = float(mean)
        self.speed_stddev = float(speed_stddev)
        self.steer_stddev = float(steer_stddev)
        self.floor = tuple(float(v) for v in floor)
        self.random = random.Random(seed)

    def solve(self, angles, wheel_speeds):
        """((vx, vy, omega), (variance of vx, vy, omega)) from the readings of the four wheels."""
        noisy_speeds = [s + self.random.gauss(self.mean, self.speed_stddev) for s in wheel_speeds]
        noisy_angles = [a + self.random.gauss(0.0, self.steer_stddev) for a in angles]
        motion = BodyFit.solve(self.geometry, noisy_angles, noisy_speeds)
        return motion, self.variance(angles, wheel_speeds)

    def variance(self, angles, wheel_speeds):
        """The floor plus what the noise of the readings makes of the fit, per axis."""
        radius = self.geometry.wheel_radius
        rows, noise = [], []
        for station, angle, speed in zip(self.geometry.stations, angles, wheel_speeds, strict=True):
            along = speed * radius * self.steer_stddev  # m/s of a steering angle error
            across = self.speed_stddev * radius  # m/s of a drive rate error
            rows += [[1.0, 0.0, -station.y], [0.0, 1.0, station.x]]
            noise += [
                (across * math.cos(angle)) ** 2 + (along * math.sin(angle)) ** 2,
                (across * math.sin(angle)) ** 2 + (along * math.cos(angle)) ** 2,
            ]
        gain = np.linalg.pinv(np.asarray(rows))
        fitted = gain @ np.diag(noise) @ gain.T
        return tuple(self.floor[i] + float(fitted[i, i]) for i in range(3))
