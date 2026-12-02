"""Fit one rigid body velocity (vx, vy, yaw rate) to the four wheel velocities.

A single wheel cannot tell a turn from a translation. Each contact point of a rigid body moves at

    vx_i = vx - w * y_i
    vy_i = vy + w * x_i

which gives eight equations in three unknowns, solved by least squares. A wheel dragged sideways
reports only its rolling speed, so the yaw rate that scrubbing causes is under-reported.
"""

from dataclasses import dataclass

import numpy as np

MAX_SAMPLE_AGE = 0.1  # s, older samples are lost input


@dataclass(frozen=True)
class Sample:
    vx: float
    vy: float
    var_x: float
    var_y: float
    stamp: float  # s, from the message
    received: float  # s, node clock


@dataclass(frozen=True)
class BodyVelocity:
    vx: float
    vy: float
    wz: float
    covariance: list  # 6 x 6 row-major twist covariance
    newest: str  # the wheel whose stamp the result carries


class BodyFit:
    def __init__(self, stations, max_sample_age=MAX_SAMPLE_AGE):
        """stations is {wheel: Station}."""
        self.max_sample_age = max_sample_age
        self.wheels = tuple(stations)
        rows = []
        for station in stations.values():
            rows.append([1.0, 0.0, -station.y])
            rows.append([0.0, 1.0, station.x])
        a = np.array(rows)
        self._pinv = np.linalg.pinv(a)
        self._unit_cov = np.linalg.inv(a.T @ a)  # per unit wheel velocity variance
        self.samples = {}
        self._new = False

    def add(self, wheel, sample):
        self.samples[wheel] = sample
        self._new = True

    def silent(self, now):
        """Wheels with nothing received in the last max_sample_age, in wheel order."""
        return [
            wheel
            for wheel in self.wheels
            if wheel not in self.samples
            or not 0.0 <= now - self.samples[wheel].received <= self.max_sample_age
        ]

    def step(self, now):
        """The body velocity, or None without new and recent data from every wheel."""
        if not self._new or self.silent(now):
            return None
        samples = [self.samples[w] for w in self.wheels]
        stamps = [s.stamp for s in samples]
        if max(stamps) - min(stamps) > self.max_sample_age:
            return None
        measured = np.array([v for s in samples for v in (s.vx, s.vy)])
        solution = self._pinv @ measured
        if not np.all(np.isfinite(solution)):
            return None
        self._new = False
        cov = self._unit_cov * max(v for s in samples for v in (s.var_x, s.var_y))
        tc = [0.0] * 36
        tc[0], tc[7], tc[35] = float(cov[0, 0]), float(cov[1, 1]), float(cov[2, 2])
        tc[14] = tc[21] = tc[28] = 1e3  # vz, roll rate and pitch rate are not observed
        vx, vy, wz = (float(v) for v in solution)
        return BodyVelocity(vx, vy, wz, tc, self.wheels[stamps.index(max(stamps))])
