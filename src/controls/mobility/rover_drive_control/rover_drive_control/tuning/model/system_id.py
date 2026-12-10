"""Fits a PlantModel to logged closed loop data (u: duty sent, y: feedback seen).

Both kinds are fitted on the rate path (duty -> rad/s): for steering the rate is given or the
centred, smoothed derivative of the angle (fitting the angle directly is fragile: a small duty
that does not move a wheel held by stiction integrates into a large drift). Output error, not one
step ahead: the model is simulated from u alone and compared with y, unbiased under noise and
with staircase feedback. For a fixed (d, tau) the output is linear in (K, K f, initial rate), so
the search is a grid over d and tau with one small least squares each, then a 1-D refinement of
tau. Samples where the joint is about stopped are left out (stiction is not in the model).
Blocked cross validation: every third block of block_s is held out, so both sets see every leg.
"""

import math

import numpy as np
from scipy.optimize import minimize_scalar

from rover_drive_control.tuning.model.plant_model import PlantModel
from rover_drive_control.tuning.model.signals import Signals


class SystemId:
    """Example:
    model = SystemId.fit("fopdt", duty, speed, ts=0.01, max_delay=0.25)
    """

    @staticmethod
    def fit(
        kind,
        u,
        y,
        ts,
        max_delay=0.25,
        friction_eps=0.05,
        rate=None,
        tau_range=(0.002, 2.0),
        stop_eps=None,
        rest_s=0.4,
        block_s=0.5,
    ):
        if kind not in ("fopdt", "integrating"):
            raise ValueError(kind)
        u, y = np.asarray(u, float), np.asarray(y, float)
        n = len(y)
        if n != len(u) or n < 50:
            raise ValueError("need >= 50 equally long samples")
        if kind == "integrating":
            w = Signals.smooth_rate(np.unwrap(y), ts) if rate is None else np.asarray(rate, float)
        else:
            w = y
        # sample and hold feedback: fit the centre of the stairs, about hold/2 later, which the
        # delay search picks up (the loop sees that delay too)
        hold = Signals.hold_length(w)
        w = Signals.centred_mean(w, hold)
        n_rest = max(5, int(rest_s / ts))
        if stop_eps is None:
            stop_eps = max(0.02, 3.0 * float(np.std(w[:n_rest])))
        s = np.tanh(w / friction_eps)
        moving = np.abs(w) >= stop_eps
        blk = max(1, int(block_s / ts))
        held = (np.arange(n) // blk) % 3 == 2
        tr, va = moving & ~held, moving & held
        if tr.sum() < 20 or va.sum() < 10:
            raise ValueError("the joint hardly moved (too few samples above stop_eps)")

        def solve(d, tau):
            a = math.exp(-ts / tau)
            x = SystemId._regressors(u, s, n, d, a)
            coef, *_ = np.linalg.lstsq(x[tr], w[tr], rcond=None)
            return float(np.sum((x[tr] @ coef - w[tr]) ** 2)), coef, x

        d, tau = SystemId._search(solve, int(round(max_delay / ts)), tau_range)
        sse, coef, x = solve(d, tau)
        k, kf = float(coef[0]), float(coef[1])
        what = x @ coef
        xn = x[tr][:, :2] / np.maximum(np.linalg.norm(x[tr][:, :2], axis=0), 1e-12)
        cond = float(np.linalg.cond(xn)) if np.all(np.isfinite(xn)) else math.inf
        return PlantModel(
            kind=kind,
            K=k,
            tau=float(tau),
            theta=d * ts,
            friction=float(kf / k if abs(k) > 1e-9 else 0.0),
            Ts=ts,
            friction_eps=friction_eps,
            hold=hold,
            r2=SystemId._r2(w[va], what[va]),
            r2_train=SystemId._r2(w[tr], what[tr]),
            cond=cond,
            rms_resid=float(math.sqrt(sse / max(1, int(tr.sum())))),
            n=n,
        )

    @staticmethod
    def _search(solve, d_max, tau_range):
        """(delay steps, tau): the grid, then a bounded refinement of tau."""
        taus = np.geomspace(tau_range[0], tau_range[1], 40)
        best = (math.inf, 0, taus[0])
        for d in range(d_max + 1):
            for tau in taus:
                sse = solve(d, tau)[0]
                if sse < best[0]:
                    best = (sse, d, tau)
        _, d, tau0 = best
        lo = math.log(max(tau_range[0], tau0 / 1.6))
        hi = math.log(min(tau_range[1], tau0 * 1.6))
        tau = tau0
        if hi > lo:
            res = minimize_scalar(
                lambda lt: solve(d, math.exp(lt))[0],
                bounds=(lo, hi),
                method="bounded",
                options={"xatol": 1e-3},
            )
            if res.fun <= best[0]:
                tau = math.exp(res.x)
        return d, tau

    @staticmethod
    def _regressors(u, s, n, d, a):
        """Columns for a fixed (d, a): duty, friction, initial condition."""
        r_u = Signals.lag(Signals.delay(u, d), a)
        r_f = Signals.lag(s, a)
        return np.column_stack([r_u, -r_f, a ** np.arange(n)])

    @staticmethod
    def _r2(y, yhat):
        v = float(np.var(y))
        if v <= 1e-12:
            return 0.0
        return 1.0 - float(np.mean((y - yhat) ** 2)) / v
