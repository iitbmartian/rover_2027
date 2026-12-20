"""Recordings of a steering made here with known noise, for the tests of the filter fit."""

import math
import random

from rover_joints.calibration.samples.sample_recorder import Sample

COUNTS = 16128.0
MAGNET_SIGMA = 3.0  # AS5600 counts
RATE_SIGMA = 0.02  # rad/s
ENCODER_SIGMA = 0.7  # quadrature counts


def raw(config, angle, rate, noise, rng):
    """The raw values of the board for a steering at `angle` rad turning at `rate` rad/s."""
    cal = config.calibration.steer
    magnet = angle * 4096 / (2 * math.pi) + noise * MAGNET_SIGMA * rng.gauss(0, 1)
    magnet = round(cal.magnet_sign * (magnet + cal.magnet_zero)) % 4096
    count = cal.quad_sign * (
        angle * COUNTS / (2 * math.pi) + noise * ENCODER_SIGMA * rng.gauss(0, 1)
    )
    gyro = (rate + noise * RATE_SIGMA * rng.gauss(0, 1)) / (
        cal.magnet_sign * cal.gyro_sign * cal.gyro_scale
    )
    return round(count + 1000) % 65536, magnet, gyro


def recording(config, seconds, angle_of, rate_of, noise=1.0, seed=1):
    rng = random.Random(seed)
    samples = []
    for i in range(int(seconds * 100)):
        t = i * 0.01
        encoder, magnet, gyro = raw(config, angle_of(t), rate_of(t), noise, rng)
        samples.append(Sample(t=t, encoder=encoder, magnet=magnet, rate=gyro))
    return samples


def moving(config, seconds=30.0, noise=1.0):
    def angle(t):
        return 0.8 * math.sin(2 * math.pi * t / 6.0)

    def rate(t):
        return 0.8 * 2 * math.pi / 6.0 * math.cos(2 * math.pi * t / 6.0)

    return recording(config, seconds, angle, rate, noise)


def at_rest(config, seconds=10.0, noise=1.0):
    return recording(config, seconds, lambda t: 0.1, lambda t: 0.0, noise, seed=3)
