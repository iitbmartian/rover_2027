"""The estimate of the rover: the UKF core fed in time order, each sensor with its own noise.

Time is passed in, there is no clock.
"""

import copy

import numpy as np

from rover_ukf_custom.model import STATE, N
from rover_ukf_custom.ukf_core import Source, UkfCore


def named_states(names, where):
    """The state indices of a list of state names."""
    unknown = [n for n in names if n not in STATE]
    if unknown:
        raise ValueError(f"{where}: unknown states {unknown}, use {STATE}")
    return tuple(STATE.index(n) for n in names)


class Estimator:
    def __init__(self, sources, q_rate, p0, **core):
        """sources is {name: Source}, q_rate the 12 process noise values per second. The other
        arguments are those of UkfCore."""
        if len(q_rate) != N or not np.all(np.isfinite(q_rate)) or np.any(np.asarray(q_rate) < 0):
            raise ValueError(f"process noise needs {N} values, finite and not negative")
        self.sources = sources
        self.q_rate = np.asarray(q_rate, dtype=float).copy()
        self.core = UkfCore(p0, **core)
        self.time = None  # s, of the state
        self.count = dict.fromkeys(sources, 0)
        self.gated = dict.fromkeys(sources, 0)
        self.out_of_order = 0

    def process(self, name, z, variance, stamp):
        """Predict to `stamp` and correct with z of source `name`. False if the data was not used.

        variance is the sensor's own variance of each value of z. A value that is not finite or not
        above zero is replaced by the default of the source.
        """
        source = self.sources[name]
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
            self.time = stamp
        variance = np.asarray(variance, dtype=float)
        good = np.isfinite(variance) & (variance > 0.0)
        r = np.diag(np.where(good, variance, source.default_variance))
        if self.core.update(source, z, r).gated:
            self.gated[name] += 1
            return False
        self.count[name] += 1
        return True

    def state_at(self, stamp):
        """(state, covariance) predicted to `stamp`, without changing the estimate."""
        if self.time is None or stamp <= self.time:
            return self.core.x.copy(), self.core.P.copy()
        ahead = copy.deepcopy(self.core)
        dt = stamp - self.time
        ahead.predict(dt, self.q_rate * dt)
        return ahead.x, ahead.P

    def report(self):
        """Counters, as plain numbers for /diagnostics."""
        out = {
            "out_of_order": self.out_of_order,
            "covariance_resets": self.core.resets,
            "covariance_repairs": self.core.repairs,
            "refused_corrections": self.core.skipped,
        }
        for name in self.sources:
            out[f"{name}.updates"] = self.count[name]
            out[f"{name}.gated"] = self.gated[name]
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
