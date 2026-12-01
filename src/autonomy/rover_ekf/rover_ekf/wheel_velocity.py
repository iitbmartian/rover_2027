"""One wheel's velocity in the body frame, from its drive rate and steering angle.

Noise can be added to the reading, or the drive rate replaced by noise, to test the filter.
"""

import math
import random

# (m/s)^2 reported even with no injected noise, because the wheels still slip and scrub
VELOCITY_VARIANCE_FLOOR = 0.01
# A ground vehicle does not move along its own z axis. Fusing vz = 0 holds the 3D filter's height.
VZ_VARIANCE = 0.01
NOISE_MODE_MAX_SPEED = 2.0  # m/s, limit on the speed drawn in noise mode


def noise_mode_problem(mean, stddev):
    """What is wrong with the values of a noise mode request, or None."""
    if not (math.isfinite(mean) and math.isfinite(stddev)):
        return f"mean and stddev must be finite, got mean {mean}, stddev {stddev}"
    if stddev < 0.0:
        return f"stddev must not be negative, got {stddev}"
    return None


class WheelVelocity:
    def __init__(self, rng=random, variance_floor=None, max_speed=None):
        self.rng = rng
        self.variance_floor = VELOCITY_VARIANCE_FLOOR if variance_floor is None else variance_floor
        self.max_speed = NOISE_MODE_MAX_SPEED if max_speed is None else max_speed
        self.noise_mode = None  # (mean, stddev) in m/s while the reading is replaced by noise

    def set_noise_mode(self, on, mean, stddev):
        """Return why the request was refused, or None. Switching off is never refused."""
        if not on:
            self.noise_mode = None
            return None
        why = noise_mode_problem(mean, stddev)
        if why is None:
            self.noise_mode = (mean, stddev)
        return why

    def step(self, drive_rate, steer_angle, radius, noise_mean, noise_stddev, steer_noise_stddev):
        """Return (vx, vy, variance of each) in m/s. drive_rate and noise are in rad/s."""
        steer_angle += self.rng.gauss(0.0, steer_noise_stddev)
        if self.noise_mode is not None:
            mean, speed_stddev = self.noise_mode
            speed = self.rng.gauss(mean, speed_stddev)
            speed = max(-self.max_speed, min(self.max_speed, speed))
        else:
            speed = (drive_rate + self.rng.gauss(noise_mean, noise_stddev)) * radius
            speed_stddev = noise_stddev * radius
        # a product, so a huge value gives inf instead of raising OverflowError
        variance = speed_stddev * speed_stddev + self.variance_floor
        return speed * math.cos(steer_angle), speed * math.sin(steer_angle), variance


def twist_covariance(variance, vz_variance=VZ_VARIANCE):
    """The 6 x 6 row-major covariance of a wheel: vx and vy measured, vz zero, no rotation."""
    cov = [0.0] * 36
    cov[0] = cov[7] = variance
    cov[14] = vz_variance
    cov[21] = cov[28] = cov[35] = 1e3
    return cov
