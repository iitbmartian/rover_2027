"""The estimate of the rover: the EKF core, one noise covariance per sensor, and an adaptation law.

The law is any object with adapt_r(info, r, r0) and
adapt_q(info, f, previous_posterior, q_step, dt, q0_step), so another law is another class and
nothing here changes. Time is passed in, there is no clock.
"""

import copy

import numpy as np

from rover_aekf_paper.ekf_core import EkfCore, Source
from rover_aekf_paper.model import STATE, N


def named_states(names, where):
    """The state indices of a list of state names."""
    unknown = [n for n in names if n not in STATE]
    if unknown:
        raise ValueError(f"{where}: unknown states {unknown}, use {STATE}")
    return tuple(STATE.index(n) for n in names)


class Estimator:
    def __init__(self, sources, law, q_rate, p0, planar=True, gate_probability=1.0, max_trace=1e6):
        """sources is {name: Source}, q_rate the 12 process noise values per second."""
        if len(q_rate) != N or not np.all(np.isfinite(q_rate)) or np.any(np.asarray(q_rate) < 0):
            raise ValueError(f"process noise needs {N} values, finite and not negative")
        self.sources = sources
        self.law = law
        self.q_rate = np.asarray(q_rate, dtype=float).copy()
        self.q0_rate = self.q_rate.copy()
        self.core = EkfCore(p0, planar, gate_probability, max_trace)
        self.time = None  # s, of the state
        self.last_dt = 0.0  # s, of the last prediction
        self.r = {}  # source name -> R, set by its first measurement
        self.r0 = {}
        self.count = dict.fromkeys(sources, 0)
        self.gated = dict.fromkeys(sources, 0)
        self.out_of_order = 0

    def process(self, name, z, variance, stamp):
        """Predict to `stamp` and correct with z of source `name`. False if the data was not used.

        variance is the sensor's own variance of each value of z, used for the first measurement of
        the source. A value that is not finite or not above zero is replaced by its default.
        """
        source = self.sources[name]
        if name not in self.r:
            variance = np.asarray(variance, dtype=float)
            good = np.isfinite(variance) & (variance > 0.0)
            start = np.where(good, variance, source.default_variance)
            self.r[name], self.r0[name] = np.diag(start), np.diag(start)
        if not np.all(np.isfinite(z)) or not np.isfinite(stamp):
            return False
        if self.time is None:
            self.time = stamp
        dt = stamp - self.time
        if dt < 0.0:
            self.out_of_order += 1
            return False
        if dt > 0.0:
            self.core.predict(dt, self.q_rate * dt)
            self.time, self.last_dt = stamp, dt
        info = self.core.update(source, z, self.r[name])
        if info.gated:
            self.gated[name] += 1
            return False
        self.count[name] += 1
        self.r[name] = self.law.adapt_r(info, self.r[name], self.r0[name])
        if self.last_dt > 0.0:
            q_step = self.law.adapt_q(
                info,
                self.core.last_f,
                self.core.previous_posterior,
                self.q_rate * self.last_dt,
                self.last_dt,
                self.q0_rate * self.last_dt,
            )
            self.q_rate = q_step / self.last_dt
        return True

    def state_at(self, stamp):
        """(state, covariance) predicted to `stamp`, without changing the estimate."""
        if self.time is None:
            return self.core.x.copy(), self.core.P.copy()
        ahead = copy.deepcopy(self.core)
        dt = stamp - self.time
        if dt > 0.0:
            ahead.predict(dt, self.q_rate * dt)
        return ahead.x, ahead.P

    def report(self):
        """What the adaptation has done, as plain numbers for /diagnostics."""
        out = {
            "out_of_order": self.out_of_order,
            "covariance_resets": self.core.resets,
            "refused_corrections": self.core.skipped,
        }
        for name in self.sources:
            out[f"{name}.updates"] = self.count[name]
            out[f"{name}.gated"] = self.gated[name]
            if name in self.r:
                out[f"{name}.r"] = [float(v) for v in np.diag(self.r[name])]
        out["q_rate"] = [float(v) for v in self.q_rate]
        return out


def build_sources(wheels, body_yaw, imu=None, gps=None):
    """The Sources of the filter. Each argument is (state names, default variance), None if unused.

    The IMU is two sources, its orientation (roll, pitch, yaw) and its rates, because an IMU without
    orientation still gives the rates.
    """

    def make(name, spec):
        names, variance = spec
        return Source(name, named_states(names, name), variance)

    sources = {f"wheel_{w}": make(f"wheel_{w}", wheels) for w in ("fl", "fr", "rl", "rr")}
    sources["body_yaw"] = make("body_yaw", body_yaw)
    if imu is not None:
        names, variance = imu
        for name, group in (
            ("imu_orientation", [n for n in names if not n.startswith("v")]),
            ("imu_rates", [n for n in names if n.startswith("v")]),
        ):
            if group:
                sources[name] = make(name, (group, variance))
    if gps is not None:
        sources["gps"] = make("gps", gps)
    return sources
