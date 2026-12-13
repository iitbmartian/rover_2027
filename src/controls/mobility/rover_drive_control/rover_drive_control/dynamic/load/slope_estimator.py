"""Where gravity points in the rover frame (x forward, y left, z up), from the IMU and the wheels.

An accelerometer measures specific force f = a - g, so speeding up or braking looks like a tilt.
A complementary filter keeps the estimate g:
    predict  g <- g - (w x g) dt                gyro: fast, but drifts
    correct  g <- g + k (G g_meas/|g_meas| - g)  g_meas = a_own - f, k = trust dt / (tau + dt)
a_own = dv/dt + w x v is the rover's own acceleration from the wheel speeds; f and v go through the
same low pass, so a transient cannot appear in one and not the other. trust is 0 (gyro only) while
the wheels slip, when |g_meas| is far from G, or when a_own is above max_accel. Parked and steady
it is still_trust even while the slip detector objects, so a bad start can heal. The IMU's own
orientation output is not used.
"""

import math
from dataclasses import dataclass

from rover_drive_control.dynamic.load.vector3 import G, Vector3


@dataclass(frozen=True)
class SlopeEstimatorSettings:
    """configs/mobility/nodes/dynamic.yaml, group slope_estimator."""

    tau: float  # s, how slowly the accelerometer corrects the gyro
    filter_tau: float  # s, low pass on f and on the body speed
    still_speed: float  # m/s, body speed that counts as standing
    still_trust: float  # trust while standing steady and the slip detector objects
    still_mag_tol: float  # standing counts only with ||f| - G| / G below this
    still_tau: float  # s, low pass of f for that test
    still_time: float  # s, standing that long before still_trust applies
    still_jump: float  # m/s^2, and the fast f within this of the slow one
    max_mismatch: float  # no correction while ||g_meas| - G| / G is above this
    max_accel: float  # m/s^2, no correction above this own acceleration
    start_speed: float  # m/s, the estimate starts only below this body speed


class SlopeEstimator:
    """Example:
    est = SlopeEstimator(settings)
    est.update(0.01, gyro=(0, 0, 0), accel=(0, 0, 9.81), v_body=(0, 0))
    est.g  # (0, 0, -9.80665)
    """

    def __init__(self, settings):
        self.s = settings
        self.reset()

    def reset(self):
        self.g = None  # m/s^2 in the rover frame, None until started
        self.f_lp = self.v_lp = self.v_prev = self.f_still = None
        self.trust = 0.0
        self.a_own = (0.0, 0.0, 0.0)
        self.t_still = 0.0

    @property
    def ready(self):
        return self.g is not None

    def update(self, dt, gyro, accel, v_body=None, slipping=False):
        """One IMU sample: gyro rad/s, accel specific force m/s^2, v_body (vx, vy) m/s or None."""
        if not dt > 0.0 or not Vector3.finite(gyro, accel):
            return
        if self.g is None:
            self._start(accel, v_body)
            return
        s = self.s
        a = dt / (s.filter_tau + dt) if s.filter_tau > 0.0 else 1.0
        self.f_lp = Vector3.lag(self.f_lp, accel, a)
        v = (v_body[0], v_body[1], 0.0) if v_body is not None else self.v_lp
        self.v_prev, self.v_lp = self.v_lp, Vector3.lag(self.v_lp, v, a)
        g = tuple(gi - wi * dt for gi, wi in zip(self.g, Vector3.cross(gyro, self.g), strict=True))
        self.g = tuple(x / Vector3.norm(g) * G for x in g)
        self.a_own = (0.0, 0.0, 0.0)
        if v_body is not None:
            dv = tuple((x - p) / dt for x, p in zip(self.v_lp, self.v_prev, strict=True))
            wxv = Vector3.cross(gyro, self.v_lp)
            self.a_own = tuple(d + w for d, w in zip(dv, wxv, strict=True))
        g_meas = tuple(ao - f for ao, f in zip(self.a_own, self.f_lp, strict=True))
        self.trust = self._trust(dt, accel, v_body, g_meas, slipping)
        if self.trust > 0.0:
            n = Vector3.norm(g_meas)
            k = self.trust * dt / (s.tau + dt)
            self.g = tuple(gi + k * (x / n * G - gi) for gi, x in zip(self.g, g_meas, strict=True))

    def _start(self, accel, v_body):
        """At rest f = -g exactly: start there, never on the move."""
        if v_body is not None and math.hypot(v_body[0], v_body[1]) > self.s.start_speed:
            return
        n = Vector3.norm(accel)
        if n < 1e-6 or abs(n - G) / G > self.s.max_mismatch:
            return  # a drop or an impact, not gravity: start on a calm sample, or the slip detector
            # (which reads this g) calls it slipping and no correction ever heals the start
        self.g = tuple(-x / n * G for x in accel)
        self.f_lp = tuple(accel)
        v = (v_body[0], v_body[1], 0.0) if v_body is not None else (0.0, 0.0, 0.0)
        self.v_lp = self.v_prev = v

    def _trust(self, dt, accel, v_body, g_meas, slipping):
        s = self.s
        still = v_body is not None and math.hypot(v_body[0], v_body[1]) < s.still_speed
        b = dt / (s.still_tau + dt)
        self.f_still = tuple(accel) if self.f_still is None else Vector3.lag(self.f_still, accel, b)
        if still and abs(Vector3.norm(self.f_still) - G) / G < s.still_mag_tol:
            self.t_still += dt
        else:
            self.t_still = 0.0
        n = Vector3.norm(g_meas)
        if n < 1e-6 or abs(n - G) / G > s.max_mismatch or Vector3.norm(self.a_own) > s.max_accel:
            return 0.0
        if not slipping:
            return 1.0
        jump = Vector3.norm(tuple(a - b for a, b in zip(self.f_lp, self.f_still, strict=True)))
        steady = self.t_still >= s.still_time and jump < s.still_jump
        return s.still_trust if steady else 0.0

    def pitch_roll(self):
        """(pitch, roll) rad as REP 103: pitch positive nose down, roll positive left side up."""
        gx, gy, gz = self.g
        return math.atan2(gx, math.hypot(gy, gz)), math.atan2(-gy, -gz)
