"""Learns k_slope while the rover is parked still on a slope.

Parked and still, each drive loop settles at exactly the duty that holds the rover, whatever
k_slope is in use, so  sum_i u_i = n k_slope sin(slope)  gives k_slope. Only on a slope above
min_slope_deg (static friction carries small loads), still for settle_time, with the wheels
straight or reversed and not slipping. Each accepted park moves the estimate by alpha, within
k_bounds times the present value. In Unity the parked duty matched the motor model to 1-3 % at 15
and 25 deg. The centre of gravity height is not learned: on a rigid chassis the split of a
parked hold between wheels depends on the integrator history.
"""

import math
from dataclasses import dataclass

from rover_drive_control.dynamic.load.vector3 import G


@dataclass(frozen=True)
class SlopeCalibratorSettings:
    """configs/mobility/nodes/dynamic.yaml, group slope_calibrator."""

    enabled: bool
    min_slope_deg: float  # deg, below this the park is not used
    still_speed: float  # m/s, body speed that counts as still
    settle_time: float  # s, parked and still this long before sampling
    sample_time: float  # s, averaging time of the duty
    max_steer_dev: float  # rad, wheels within this of straight or reversed
    alpha: float  # weight of a new measurement
    k_low: float  # a new k_slope is kept within k_low..k_high times the present one
    k_high: float


class SlopeCalibrator:
    """Example:
    cal = SlopeCalibrator(["fl", "fr", "bl", "br"], k0=0.5, settings=settings)
    if cal.update(dt, parked, body_speed, g, steer, duty):
        term.learned(cal.k, term.cg_height)
    """

    def __init__(self, wheels, k0, settings):
        self.wheels = list(wheels)
        self.s = settings
        self.k = k0
        self.updates = 0
        self.last = None  # (measured k, sin of the slope), for diagnostics
        self._t_still = 0.0
        self._acc = []

    def update(self, dt, parked, body_speed, g, steer, duty, slipping=False):
        """True when the estimate changed. steer {wheel: rad}, duty {wheel: drive duty}."""
        if not self._usable(parked, body_speed, g, steer, duty, slipping):
            self._t_still, self._acc = 0.0, []
            return False
        s = self.s
        self._t_still += dt
        if self._t_still < s.settle_time:
            return False
        # duty along the rover's +x: a reversed wheel pushes forward with a negative duty
        along = sum(duty[w] * (1.0 if math.cos(steer[w]) > 0.0 else -1.0) for w in self.wheels)
        self._acc.append((along, g[0]))
        if self._t_still < s.settle_time + s.sample_time:
            return False
        total = sum(a for a, _ in self._acc) / len(self._acc)
        sin_fwd = -sum(gx for _, gx in self._acc) / len(self._acc) / G
        self._t_still, self._acc = 0.0, []
        k_new = total / (len(self.wheels) * sin_fwd)
        self.last = (k_new, sin_fwd)
        if k_new <= 0.0:
            return False
        if self.k > 0.0:
            k_new = min(max(k_new, s.k_low * self.k), s.k_high * self.k)
            self.k += s.alpha * (k_new - self.k)
        else:
            self.k = k_new
        self.updates += 1
        return True

    def _usable(self, parked, body_speed, g, steer, duty, slipping):
        s = self.s
        if not parked or slipping or g is None or abs(body_speed) >= s.still_speed:
            return False
        if not all(w in duty and w in steer for w in self.wheels):
            return False
        if any(abs(math.remainder(steer[w], math.pi)) >= s.max_steer_dev for w in self.wheels):
            return False
        return abs(g[0] / G) >= math.sin(math.radians(s.min_slope_deg))
