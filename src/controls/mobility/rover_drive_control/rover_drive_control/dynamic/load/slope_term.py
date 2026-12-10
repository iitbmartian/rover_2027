"""The drive duty that holds the rover's weight on a slope, per wheel.

For a wheel steered to d (rolling direction (cos d, sin d)) and gravity g in the rover frame:
    s = -(g . dir) / G                        sin of the slope along the wheel, uphill positive
    u = k_slope * share * soft_deadband(s)    clamped to max_duty, rate limited
k_slope is the duty per unit sin: calibrate it on a known ramp, or let SlopeCalibrator learn it.
share is the static weight transfer with the centre of gravity cg_height above the ground
(0: equal shares):  share_i = 1 + n h (g_x x_i / sum x^2 + g_y y_i / sum y^2) / (-g_z).
k_slope 0 gives no output.
"""

import math
from dataclasses import dataclass

from rover_drive_control.dynamic.load.vector3 import G


@dataclass(frozen=True)
class SlopeTermSettings:
    """configs/mobility/nodes/dynamic.yaml, group slope_term."""

    k_slope: float  # duty per unit sin(slope), 0 is off
    cg_height: float  # m above the ground, for the load shares, 0 is equal shares
    max_duty: float  # largest |slope duty| of one wheel
    deadband: float  # |sin| below this gives 0, and the band is taken off above it
    rate_limit: float  # duty/s per wheel, 0 is off
    min_share: float  # smallest load share of one wheel
    imu_timeout: float  # s, an older IMU sample ramps the term to 0


class SlopeTerm:
    """Example:
    term = SlopeTerm({"fl": (0.4, 0.3), ...}, settings)
    term.compute(g, {"fl": 0.0, ...}, dt=0.01)  # {"fl": duty, ...}
    """

    def __init__(self, stations, settings):
        """stations: {wheel: (x, y)} m from the rover centre."""
        self.st = dict(stations)
        self.k_slope, self.cg_height = settings.k_slope, settings.cg_height  # learned later
        self.s = settings
        self.sx2 = sum(x * x for x, _ in self.st.values()) or 1.0
        self.sy2 = sum(y * y for _, y in self.st.values()) or 1.0
        self.reset()

    def reset(self):
        self.out = dict.fromkeys(self.st, 0.0)

    def shares(self, g):
        gx, gy, gz = g
        if self.cg_height <= 0.0 or gz >= -1e-6:
            return dict.fromkeys(self.st, 1.0)
        n, h = len(self.st), self.cg_height
        return {
            w: max(self.s.min_share, 1.0 + n * h * (gx * x / self.sx2 + gy * y / self.sy2) / -gz)
            for w, (x, y) in self.st.items()
        }

    def compute(self, g, steer, dt):
        """g: gravity in the rover frame, None ramps to 0; steer {wheel: rad}. -> {wheel: duty}."""
        s = self.s
        target = dict.fromkeys(self.st, 0.0)
        if self.k_slope > 0.0 and g is not None:
            share = self.shares(g)
            for w in self.st:
                d = steer.get(w)
                if d is None or not math.isfinite(d):
                    continue
                sin_along = -(g[0] * math.cos(d) + g[1] * math.sin(d)) / G
                size = max(0.0, abs(sin_along) - s.deadband)
                u = math.copysign(self.k_slope * share[w] * size, sin_along)
                target[w] = max(-s.max_duty, min(s.max_duty, u))
        for w, u in target.items():
            if s.rate_limit > 0.0 and dt > 0.0:
                step = s.rate_limit * dt
                u = max(self.out[w] - step, min(self.out[w] + step, u))
            self.out[w] = u
        return dict(self.out)

    def learned(self, k_slope, cg_height):
        """A value SlopeCalibrator measured, applied once the rover moves again."""
        self.k_slope, self.cg_height = k_slope, cg_height
