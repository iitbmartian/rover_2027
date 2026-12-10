"""Stability and peak sensitivity of the sampled loop, exactly as it runs: the discrete plant of
the PlantModel (zero order hold, integer delay) and the discrete Pid (backward Euler I, D on the
measurement through its low pass, the Smith predictor when on).

Ms = max |1 / (1 + L(e^{jwTs}))| over 0 < w < pi/Ts; Ms <= 1.5 gives a gain margin of 3 or more
and a phase margin of 38.9 deg or more.
"""

import math

import numpy as np


class LoopMargins:
    """Example:
    ms, w_peak = LoopMargins.peak_sensitivity(model, gains)
    """

    @staticmethod
    def plant_poly(model):
        """(B, A) in powers of z^-1."""
        a, d, k, ts = model.a, model.delay_steps, model.K, model.Ts
        if model.kind == "fopdt":
            b = np.zeros(d + 2)
            b[d + 1] = (1 - a) * k
            return b, np.array([1.0, -a])
        b = np.zeros(d + 3)
        b[d + 2] = (1 - a) * k * ts
        return b, np.convolve([1.0, -a], [1.0, -1.0])

    @staticmethod
    def controller_poly(g, ts):
        """The feedback part u = -C(z) y of the Pid. (B, A) in powers of z^-1."""
        alpha = ts / (g.d_filter_tau + ts) if g.d_filter_tau > 0.0 else 1.0
        one_m = np.array([1.0, -1.0])
        filt = np.array([1.0, -(1.0 - alpha)])
        a = np.convolve(one_m, filt)
        b = g.kp * a
        b = LoopMargins._add(b, g.ki * ts * filt)
        b = LoopMargins._add(b, (g.kd * alpha / ts) * np.convolve(one_m, one_m))
        if g.sp_k <= 0.0:
            return b, a
        # Smith predictor: the PID acts on y + M u, M = Gm (1 - z^-n) => u = -[C / (1 + C M)] y
        am = math.exp(-ts / g.sp_tau) if g.sp_tau > 0.0 else 0.0
        a_m = np.array([1.0, -am])
        b_m = np.array([0.0, (1.0 - am) * g.sp_k])
        n = int(round(g.sp_delay / ts))
        one_mn = np.zeros(n + 1)
        one_mn[0], one_mn[n] = 1.0, one_mn[n] - 1.0
        a_sp = LoopMargins._add(np.convolve(a, a_m), np.convolve(b, np.convolve(b_m, one_mn)))
        return np.convolve(b, a_m), a_sp

    @staticmethod
    def _add(p, q):
        out = np.zeros(max(len(p), len(q)))
        out[: len(p)] += p
        out[: len(q)] += q
        return out

    @staticmethod
    def spectral_radius(model, g):
        bg, ag = LoopMargins.plant_poly(model)
        bc, ac = LoopMargins.controller_poly(g, model.Ts)
        char = LoopMargins._add(np.convolve(ag, ac), np.convolve(bg, bc))
        return float(np.max(np.abs(np.roots(np.trim_zeros(char, "b")))))

    @staticmethod
    def loop_gain(model, g, w):
        zinv = np.exp(-1j * w * model.Ts)
        bg, ag = LoopMargins.plant_poly(model)
        bc, ac = LoopMargins.controller_poly(g, model.Ts)

        def at(p):
            return np.polyval(p[::-1], zinv)

        return (at(bg) * at(bc)) / (at(ag) * at(ac))

    @staticmethod
    def peak_sensitivity(model, g, n=3000):
        """(Ms, w at the peak); inf when the closed loop is unstable."""
        if LoopMargins.spectral_radius(model, g) >= 1.0 - 1e-9:
            return math.inf, float("nan")
        w = np.geomspace(1e-3, math.pi / model.Ts * 0.999, n)
        s = 1.0 / np.abs(1.0 + LoopMargins.loop_gain(model, g, w))
        i = int(np.argmax(s))
        return float(s[i]), float(w[i])
