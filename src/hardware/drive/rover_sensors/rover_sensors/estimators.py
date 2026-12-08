"""Feedback estimators of the real rover: steering angle and wheel speed from raw counts.

SteerEstimator is the electronics team's steering filter in SI units (rad, rad/s). The state is
[angle, rate]. Model: angle' = angle + dt * rate, rate' = (1 - dt / t_motor) * rate. The
measurements are the absolute angle, the quadrature angle and the rate sensor, together or one at a
time. A sensor reported down is left out by zeroing its row of H.

TickVelocity is wheel speed from a free running encoder counter, safe across rollover and averaged
over a short window.
"""

import math

import numpy as np
from rover_drive_kinematics.angles.wrap import Angles

H = np.array([[1.0, 0.0], [1.0, 0.0], [0.0, 1.0]])
MAX_GAP = 1.0  # s, longest prediction: the rate has decayed to nothing long before


class SteerEstimator:
    def __init__(
        self, t_motor=0.15, q_diag=(0.001, 0.01), r_diag=(0.05, 0.02, 0.01), q_period=0.01
    ):
        """q_diag: process noise of q_period s. r_diag: noise of absolute angle, quadrature angle
        and rate."""
        if not (math.isfinite(t_motor) and t_motor > 0.0):
            raise ValueError("t_motor must be > 0")
        if len(q_diag) != 2 or not all(math.isfinite(q) and q >= 0.0 for q in q_diag):
            raise ValueError("q_diag needs two values >= 0")
        if len(r_diag) != 3 or not all(math.isfinite(r) and r > 0.0 for r in r_diag):
            raise ValueError("r_diag needs three values > 0 (0 would mean 'trust fully')")
        self.q_period = float(q_period)
        self.t_motor = float(t_motor)
        self.Q = np.diag([float(q) for q in q_diag])
        self.R = np.diag([float(r) for r in r_diag])
        self.x = np.zeros(2)
        self.P = np.eye(2)
        self.initialised = False

    def reset(self, theta=0.0, theta_dot=0.0):
        self.x = np.array([Angles.wrap(theta), theta_dot])
        self.P = np.eye(2) * 0.01
        self.initialised = True

    def predict(self, dt):
        if dt <= 0.0:
            return
        # in steps of about q_period, with the noise scaled to the step, so the filter behaves the
        # same whatever the sample rate
        dt = min(dt, MAX_GAP)
        steps = max(1, round(dt / self.q_period))
        h = dt / steps
        F = np.array([[1.0, h], [0.0, max(0.0, 1.0 - h / self.t_motor)]])
        Q = self.Q * (h / self.q_period)
        for _ in range(steps):
            self.x = F @ self.x
            self.P = F @ self.P @ F.T + Q
        self.x[0] = Angles.wrap(self.x[0])

    def update(self, z, trust=(1, 1, 1)):
        """z = (absolute angle, quadrature angle, rate), None for a missing one."""
        use = [
            1.0 if (t and v is not None and math.isfinite(v)) else 0.0
            for v, t in zip(z, trust, strict=True)
        ]
        if not any(use):
            return
        if not self.initialised:
            # start from the first angle, absolute or quadrature, instead of converging from 0.
            # A rate alone says nothing about the angle: wait for one.
            first = next((z[i] for i in (0, 1) if use[i]), None)
            if first is None:
                return
            self.reset(first)
        Heff = H * np.array(use).reshape(-1, 1)
        zz = [float(v) if u else 0.0 for v, u in zip(z, use, strict=True)]
        pred = Heff @ self.x
        y = np.array(
            [
                use[0] * Angles.wrap(zz[0] - pred[0]),
                use[1] * Angles.wrap(zz[1] - pred[1]),
                use[2] * (zz[2] - pred[2]),
            ]
        )
        S = Heff @ self.P @ Heff.T + self.R
        K = self.P @ Heff.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[0] = Angles.wrap(self.x[0])
        self.P = (np.eye(2) - K @ Heff) @ self.P

    @property
    def theta(self):
        return float(self.x[0])

    @property
    def theta_dot(self):
        return float(self.x[1])


def signed_tick_delta(new, old, modulus):
    """new - old of a free running counter with `modulus` counts, across rollover.

    A step of exactly half the range is as far forward as back. It is read as forward (positive),
    the same whichever counter value is newer: a wheel does not turn half the range in one sample.
    """
    d = (new - old) % modulus
    return d - modulus if d > modulus / 2 else d


class TickVelocity:
    """Counter samples (time s, raw count) to counts/s over the last `window` seconds."""

    def __init__(self, counter_bits=16, window=0.1, max_age=0.5):
        if counter_bits <= 0:
            raise ValueError("counter_bits must be > 0")
        self.mod = 1 << int(counter_bits)
        self.window = float(window)
        self.max_age = float(max_age)
        self.samples = []  # (t, unwrapped count)
        self.unwrapped = None
        self.last_raw = None

    def add(self, t, raw):
        raw = int(raw)
        if self.samples and self.samples[0][0] <= t < self.samples[-1][0]:
            return  # one late sample inside the window: drop it alone, the window stays valid
        if self.last_raw is None:
            self.unwrapped = 0
        else:
            self.unwrapped += signed_tick_delta(raw, self.last_raw, self.mod)
        self.last_raw = raw
        if self.samples and t < self.samples[-1][0]:
            self.samples.clear()  # the clock jumped back, older samples cannot be compared
        self.samples.append((float(t), self.unwrapped))
        # keep one sample older than the window so the span covers it
        while len(self.samples) > 2 and self.samples[1][0] <= t - self.window:
            self.samples.pop(0)

    def rate(self, now=None):
        """counts/s, or None until two samples span time, and when the newest one is stale."""
        if len(self.samples) < 2:
            return None
        (t0, c0), (t1, c1) = self.samples[0], self.samples[-1]
        if now is not None and not 0.0 <= now - t1 <= self.max_age:
            return None
        if t1 - t0 <= 1e-6:
            return None
        return (c1 - c0) / (t1 - t0)
