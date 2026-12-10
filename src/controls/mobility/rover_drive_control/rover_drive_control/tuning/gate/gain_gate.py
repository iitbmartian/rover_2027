"""The checks a model and a candidate must pass before the candidate may touch a motor."""

import dataclasses
import math

import numpy as np

from rover_drive_control.tuning.checks.loop_margins import LoopMargins
from rover_drive_control.tuning.checks.move_metrics import MoveMetrics


class GainGate:
    """Example:
    reasons = GainGate.model_problems(model, y, noise, settings)
    reasons, metrics = GainGate.evaluate(model, gains, settings)
    """

    @staticmethod
    def model_problems(model, y, noise_sigma, s):
        reasons = []
        if not math.isfinite(model.K) or model.K <= 0.0:
            reasons.append(f"plant gain K={model.K:.3g} is not positive (sign flip or no response)")
        if not (model.r2 >= s.r2_min):
            reasons.append(f"held-out fit R2={model.r2:.3f} < {s.r2_min}")
        if not (model.cond <= s.cond_max):
            reasons.append(f"regressors ill-conditioned (cond={model.cond:.3g})")
        spread = float(np.std(y if model.kind == "fopdt" else np.unwrap(y)))
        if noise_sigma > 0.0 and spread < s.snr_min * noise_sigma:
            reasons.append(
                f"excitation too small: std(y)={spread:.3g} < {s.snr_min} x noise {noise_sigma:.3g}"
            )
        if spread < 1e-6:
            reasons.append("the joint did not move")
        if model.theta >= s.max_delay - 0.5 * s.ts:
            reasons.append(f"delay at the search limit ({model.theta:.3f} s): unreliable")
        return reasons

    @staticmethod
    def bound_problems(g, base, s):
        reasons = []
        for k, (lo, hi) in s.bounds.items():
            v, ref = getattr(g, k), getattr(base, k)
            if not math.isfinite(v) or v < 0.0:
                reasons.append(f"{k}={v:.3g} not finite/positive")
            elif ref > 0.0 and not (lo * ref <= v <= hi * ref):
                reasons.append(f"{k}={v:.4g} outside [{lo}, {hi}] x default {ref:.4g}")
            elif ref == 0.0 and k == "ks" and v > s.ks_abs_max:
                reasons.append(f"ks={v:.3g} > {s.ks_abs_max}")
        if g.ks > s.ks_abs_max:
            reasons.append(f"ks={g.ks:.3g} > {s.ks_abs_max}")
        if g.kf > s.ks_abs_max:
            reasons.append(f"kf={g.kf:.3g} > {s.ks_abs_max}")
        return reasons

    @staticmethod
    def only_upper_bound_failed(reasons):
        """True when every reason is a gain above its upper bound."""
        return bool(reasons) and all(
            "outside [" in r and "x default" in r and GainGate._above(r) for r in reasons
        )

    @staticmethod
    def _above(reason):
        # "ki=2.032 outside [0.02, 4.0] x default 0.5"
        try:
            val = float(reason.split("=")[1].split()[0])
            _, hi = (float(x) for x in reason.split("[")[1].split("]")[0].split(","))
            return val > hi * float(reason.rsplit(" ", 1)[1])
        except (IndexError, ValueError):
            return False

    @staticmethod
    def relaxed(s):
        """s with the kp, ki and kd upper bound raised to bound_hi_consistent."""
        b = dict(s.bounds)
        for k in ("kp", "ki", "kd"):
            b[k] = (b[k][0], max(b[k][1], s.bound_hi_consistent))
        return dataclasses.replace(s, bounds=b)

    @staticmethod
    def perturbed(model, s):
        """(more gain and more delay model, extra delay steps). With sample and hold feedback a
        pure delay underestimates the lag near the hold rate: at least one hold period more; a
        measured jitter adds its own."""
        extra = max(
            1,
            math.ceil((s.theta_perturb - 1.0) * model.delay_steps),
            model.hold if model.hold > 1 else 0,
        )
        if s.jitter > 0.0:
            extra += math.ceil(s.jitter / s.ts - 1e-9)
        return model.scaled(k_scale=s.k_perturb, extra_delay_steps=extra), extra

    @staticmethod
    def evaluate(model, g, s):
        """-> (reasons, metrics) of gains g on model."""
        reasons, m = [], {}
        ms, w_pk = LoopMargins.peak_sensitivity(model, g)
        pert, extra = GainGate.perturbed(model, s)
        m["perturbed_extra_delay_s"] = extra * s.ts
        ms_p, _ = LoopMargins.peak_sensitivity(pert, g)
        m.update(ms=ms, ms_w=w_pk, ms_perturbed=ms_p)
        if not ms <= s.ms_max:
            reasons.append(f"Ms={ms:.2f} > {s.ms_max}")
        if not ms_p <= s.ms_max_perturbed:
            reasons.append(f"Ms(perturbed)={ms_p:.2f} > {s.ms_max_perturbed}")
        v = MoveMetrics.verify(
            model, g, s.verify_amp, s.verify_hold, s.verify_rate, band_abs=s.verify_band_abs
        )
        for k in ("overshoot", "settle", "ss_err", "iae", "flips", "sat_frac", "settled"):
            m[f"pred_{k}"] = v[k]
        m["pred_overshoot_abs"] = v["overshoot"] * abs(s.verify_amp)
        if s.overshoot_abs_max > 0.0:
            if m["pred_overshoot_abs"] > s.overshoot_abs_max:
                over = m["pred_overshoot_abs"]
                reasons.append(f"predicted overshoot {over:.3f} > {s.overshoot_abs_max}")
        elif v["overshoot"] > s.overshoot_max:
            reasons.append(
                f"predicted overshoot {100 * v['overshoot']:.1f} % > {100 * s.overshoot_max:.0f} %"
            )
        if not v["settled"]:
            reasons.append("predicted response does not settle")
        reasons += GainGate._nonlinear(model, pert, g, s)
        if s.hold_jitter_max > 0.0:
            jit = MoveMetrics.hold(model, g, s.verify_amp, s.verify_rate, s.hold_check_time)
            m["pred_hold_jitter"] = jit
            if jit > s.hold_jitter_max:
                reasons.append(
                    f"predicted hunting when parked: back-and-forth {jit:.4f} > {s.hold_jitter_max}"
                )
        return reasons, m

    @staticmethod
    def _nonlinear(model, pert, g, s):
        """A relay plus delay limit cycle the linear checks cannot see: the move with the feedback
        gains x nonlinear_gain_margin, on the model and the perturbed one."""
        if not s.nonlinear_gain_margin > 1.0:
            return []
        band = max(s.verify_band_abs, 0.05 * abs(s.verify_amp))
        k = s.nonlinear_gain_margin
        hot = dataclasses.replace(g, kp=g.kp * k, ki=g.ki * k, kd=g.kd * k)
        for mdl, name in ((model, "nominal"), (pert, "perturbed")):
            vh = MoveMetrics.verify(
                mdl, hot, s.verify_amp, s.verify_hold, s.verify_rate, band_abs=s.verify_band_abs
            )
            if (vh["flips"] > 4 and vh["ss_err"] >= band) or vh["sat_frac"] >= 0.2:
                return [
                    f"oscillates on the {name} model with the gains x{k:g} "
                    f"({vh['flips']} sign changes)"
                ]
        return []
