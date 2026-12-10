"""The real Pid against the identified model, nonlinear: saturation, deadzone, friction with
sticking, anti windup, and the disturbance observer when given.

Stiction: a stopped joint stays stopped while |u| does not exceed the friction, and a moving joint
that would reverse within one sample stops instead; without it the stick-slip hunting a strong
integral causes on a parked steering wheel cannot be predicted. i0: the integral a parked joint
held by stiction may keep, up to about the friction; the next move starts with that kick.
"""

import dataclasses
import math

import numpy as np

from rover_drive_control.dynamic.load.disturbance_observer import DisturbanceObserver
from rover_drive_control.pid.pid import Pid


class ClosedLoop:
    """Example:
    y, u = ClosedLoop.simulate(model, gains, setpoints, rates)
    """

    @staticmethod
    def simulate(
        model,
        g,
        sp,
        sp_rate=None,
        noise_std=0.0,
        seed=0,
        stiction=True,
        i0=0.0,
        observer=None,
        load=None,
    ):
        """observer: ObserverSettings, run as in DynamicLoops; load: duty per sample, like -u."""
        sp = np.asarray(sp, float)
        sp_rate = np.zeros_like(sp) if sp_rate is None else np.asarray(sp_rate, float)
        pid = Pid(dataclasses.replace(g, angular=False))
        pid.integral = max(-g.i_limit, min(g.i_limit, i0))
        integrating = model.kind == "integrating"
        obs = None
        if observer is not None:
            obs = DisturbanceObserver(observer, 2 if integrating else 1, False)
        u_last = 0.0
        rng = np.random.default_rng(seed)
        a, d, k_gain, ts = model.a, model.delay_steps, model.K, model.Ts
        fric, eps = model.friction, model.friction_eps
        n = len(sp)
        ys, us = np.empty(n), np.empty(n)
        ubuf = [0.0] * (d + 1)
        w = pos = 0.0
        for k in range(n):
            y = pos if integrating else w
            ym = y + (rng.normal(0.0, noise_std) if noise_std else 0.0)
            rate = w if integrating else None
            ua = 0.0
            if obs is not None:
                ua = obs.update(ym, u_last, ts, freeze=obs.in_hold(sp[k] - ym, sp_rate[k]))
            u = pid.update(sp[k], ym, ts, measured_rate=rate, setpoint_rate=sp_rate[k], u_add=ua)
            u_last = u
            ys[k], us[k] = y, u
            ubuf.append(u)
            u_del = ubuf.pop(0)
            if load is not None:
                u_del -= load[k]
            w_next = ClosedLoop._step(w, u_del, a, k_gain, fric, eps, stiction)
            if integrating:
                pos += ts * w
            w = w_next
        return ys, us

    @staticmethod
    def _step(w, u_del, a, k_gain, fric, eps, stiction):
        if not (stiction and fric > 0.0):
            return a * w + (1 - a) * k_gain * (u_del - fric * math.tanh(w / eps))
        if w == 0.0:
            if abs(u_del) <= fric:
                return 0.0
            return (1 - a) * k_gain * (u_del - math.copysign(fric, u_del))
        w_next = a * w + (1 - a) * k_gain * (u_del - math.copysign(fric, w))
        return 0.0 if w_next * w < 0.0 else w_next  # friction stops it inside the sample
