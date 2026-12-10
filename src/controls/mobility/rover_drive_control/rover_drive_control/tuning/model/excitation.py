"""Setpoint programs for identification and verification, sampled at Ts.

The tuner excites the plant through the running loops: it only chooses setpoints. A program is a
list of legs (target, hold s[, rate]); the setpoint moves to each target at the rate (inf: a
step), then holds. The arrays are what is published every Ts: the setpoint and its rate (the
steering loops use the rate as feedforward). Drive legs use several amplitudes and steering legs
several ramp rates, so the plant gain and the friction can be told apart; drive legs alternate
+a and -a, so the rover ends about where it started.
"""

import math

import numpy as np


class Excitation:
    """Example:
    sp, rate = Excitation.program(Excitation.verify_legs(0.3, 3.0), Ts=0.01, rate=1.0)
    """

    @staticmethod
    def program(legs, ts, rate=math.inf, start=0.0):
        """legs: [(target, hold)] or [(target, hold, leg rate)] -> (sp, sp_rate) arrays."""
        sp, rt = [], []
        x = start
        for leg in legs:
            target, hold = leg[0], leg[1]
            r = leg[2] if len(leg) > 2 else rate
            if math.isfinite(r) and r > 0.0:
                step = r * ts
                while abs(target - x) > 1e-12:
                    dx = max(-step, min(step, target - x))
                    x += dx
                    sp.append(x)
                    rt.append(dx / ts)
            else:
                x = target
            n = max(1, int(round(hold / ts)))
            sp.extend([x] * n)
            rt.extend([0.0] * n)
        return np.array(sp), np.array(rt)

    @staticmethod
    def _clamped(amps, max_amp):
        return [math.copysign(min(abs(a), max_amp), a) for a in amps if a != 0.0]

    @staticmethod
    def drive_legs(amps, hold, max_amp, settle=0.5):
        """+a, -a for each amplitude (rad/s), then back to 0."""
        legs = [(0.0, settle)]
        for a in Excitation._clamped(amps, max_amp):
            legs += [(abs(a), hold), (-abs(a), hold)]
        legs.append((0.0, hold))
        return legs

    @staticmethod
    def steer_legs(amps, hold, max_amp, rates, settle=0.5):
        """+a, -a around straight ahead for each (amplitude rad, ramp rate rad/s) pair, then 0.
        Two rates at least: at one speed the duty takes two levels only, and the plant gain
        cannot be told apart from the friction."""
        if len(rates) != len(amps):
            raise ValueError("one ramp rate per amplitude")
        legs = [(0.0, settle)]
        for a, r in zip(Excitation._clamped(amps, max_amp), rates, strict=False):
            legs += [(abs(a), hold, r), (-abs(a), hold, r)]
        legs.append((0.0, hold, min(rates)))
        return legs

    @staticmethod
    def verify_legs(amp, hold, settle=0.5):
        """One move out and back: the model check and the verification on the rover."""
        return [(0.0, settle), (amp, hold), (0.0, hold)]
