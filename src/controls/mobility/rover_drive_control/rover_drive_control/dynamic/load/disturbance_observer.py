"""An extended state observer (ESO) beside one PID: it adds the duty against the load the
identified model does not explain.

The joint is written as  speed' = -speed/tau + b0 u + f  (order 1, drive) or
angle'' = -angle'/tau + b0 u + f  (order 2, steering). b0 (K / tau of the tuner's fit) is how much
acceleration one unit of duty gives, f everything else: friction, slope, sand, a wrong b0. The
observer runs that model beside the joint with f as one more state, corrected by the mismatch with
the measurement; its poles are all at exp(-wo dt). It is fed the duty actually applied, without
feedforward that already cancels a known load (the slope term), so it neither mistakes its own
clamp for a load nor cancels the slope twice. Its output is -f/b0, clamped and rate limited.

Parked on target (steady setpoint, error inside hold_band) it holds its output, eased down to
hold_cap: on a coarse encoder the observer otherwise chases the count steps and the wheel hunts.
"""

import math
from dataclasses import dataclass

import numpy as np
from rover_drive_kinematics.angles.wrap import Angles


@dataclass(frozen=True)
class ObserverSettings:
    """configs/mobility/nodes/dynamic.yaml, group observer.steer (order 2) or observer.drive."""

    b0: float  # rad/s^2 per unit duty (rad/s per s for the drive), K / tau of the tuner's fit
    tau: float  # s, the model's lag, so the velocity feedforward is not counted twice
    wo: float  # rad/s, observer bandwidth, well below 1 / loop delay
    out_limit: float  # largest |duty| it adds
    rate_limit: float  # duty/s, 0 is off
    hold_band: float  # rad (or rad/s), parked hold band, 0 is off
    hold_cap: float  # largest |duty| it keeps while held, .inf holds as is
    ki_scale: float  # the PID's ki times this while the observer runs (it removes steady errors)


class DisturbanceObserver:
    """Example:
    obs = DisturbanceObserver(settings, order=2, angular=True)
    u_add = obs.update(angle, duty_applied_last_step, dt=0.01)
    """

    def __init__(self, settings, order, angular):
        self.s, self.order, self.angular = settings, order, angular
        self._mats = None
        self.reset()

    def reset(self):
        self.z = None
        self.u_add = 0.0

    def in_hold(self, error, setpoint_rate):
        """True while parked on target: steady setpoint, |error| inside hold_band."""
        if self.s.hold_band <= 0.0:
            return False
        if self.angular:
            error = Angles.wrap(error)
        return abs(setpoint_rate) < 1e-9 and abs(error) < self.s.hold_band

    def update(self, measurement, u_applied, dt, freeze=False):
        """-> the duty to add before the PID's clamp. freeze: hold it (parked)."""
        s = self.s
        if not dt > 0.0 or not math.isfinite(measurement) or not math.isfinite(u_applied):
            return self.u_add
        if freeze and self.z is not None:
            return self._hold(measurement, dt)
        a_m, b_m, l_m = self._matrices(dt)
        z = self.z or [float(measurement)] + [0.0] * self.order
        e = measurement - z[0]
        if self.angular:
            e = Angles.wrap(e)
        n = len(z)
        z = [
            sum(a_m[i][k] * z[k] for k in range(n)) + b_m[i] * u_applied + l_m[i] * e
            for i in range(n)
        ]
        if self.angular:
            z[0] = Angles.wrap(z[0])
        lim_f = s.out_limit * s.b0
        z[-1] = max(-lim_f, min(lim_f, z[-1]))  # no wind up of f
        self.z = z
        target = -z[-1] / s.b0
        if s.rate_limit > 0.0:
            step = s.rate_limit * dt
            target = max(self.u_add - step, min(self.u_add + step, target))
        self.u_add = max(-s.out_limit, min(s.out_limit, target))
        return self.u_add

    def _hold(self, measurement, dt):
        """The states follow the measurement; f stays, eased to hold_cap, so leaving is bumpless."""
        s = self.s
        self.z[0] = measurement
        if self.order == 2:
            self.z[1] = 0.0
        if math.isfinite(s.hold_cap):
            target = max(-s.hold_cap, min(s.hold_cap, self.u_add))
            step = s.rate_limit * dt if s.rate_limit > 0.0 else math.inf
            self.u_add = max(self.u_add - step, min(self.u_add + step, target))
            self.z[-1] = -self.u_add * s.b0
        return self.u_add

    def _matrices(self, dt):
        key = round(dt, 6)
        if self._mats is None or self._mats[0] != key:
            self._mats = (key, *ObserverModel.matrices(self.order, self.s, dt))
        return self._mats[1:]


class ObserverModel:
    """The discrete model and the observer gain (Ackermann's formula), as plain floats."""

    @staticmethod
    def matrices(order, s, dt):
        a = math.exp(-dt / s.tau) if s.tau > 0.0 else 1.0
        g = s.tau * (1.0 - a) if s.tau > 0.0 else dt  # integral of exp over one step
        if order == 1:
            a_m = np.array([[a, g], [0.0, 1.0]])
            b_m = np.array([s.b0 * g, 0.0])
        else:
            a_m = np.array([[1.0, g, 0.5 * dt * g], [0.0, a, g], [0.0, 0.0, 1.0]])
            b_m = np.array([0.5 * s.b0 * dt * g, s.b0 * g, 0.0])
        n = order + 1
        c = np.zeros(n)
        c[0] = 1.0
        obs = np.array([c @ np.linalg.matrix_power(a_m, i) for i in range(n)])
        coeffs = np.poly([math.exp(-s.wo * dt)] * n)
        phi = sum(k * np.linalg.matrix_power(a_m, n - i) for i, k in enumerate(coeffs))
        e_n = np.zeros(n)
        e_n[-1] = 1.0
        l_m = phi @ np.linalg.solve(obs, e_n)
        return (
            tuple(tuple(float(x) for x in r) for r in a_m),
            tuple(float(x) for x in b_m),
            tuple(float(x) for x in l_m),
        )
