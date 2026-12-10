"""Whether the disturbance observer may be offered for a loop, on the identified model.

PID (ki scaled) plus observer must pass the PID gate's own response limits on the model, on the
perturbed model, and with the observer's b0 wrong by each factor of b0_errs; it must not hunt more
parked, its move IAE must stay within iae_slack of the PID alone, and it must help: after a load
step while parked (scrub, side slope) its IAE is at most load_gain x the PID's. Fastest observer
first. A pass is necessary, not sufficient: the model hides part of the real chain. Report only;
it changes no gain.
"""

import dataclasses
import math
from dataclasses import dataclass, fields

from rover_drive_control.dynamic.load.disturbance_observer import ObserverSettings
from rover_drive_control.tuning.checks.move_metrics import MoveMetrics
from rover_drive_control.tuning.gate.gain_gate import GainGate


@dataclass(frozen=True)
class ObserverGateSettings:
    """configs/mobility/nodes/autotune.yaml, group steer.observer_gate."""

    wo_ladder: tuple  # rad/s, fastest observer first
    ki_scale: float  # the PID's ki x this while the observer runs
    out_limit: float  # duty
    rate_limit: float  # duty/s
    b0_errs: tuple  # the observer's b0 wrong by these factors
    tau_min: float  # s, floor of the lag in b0 = K / tau
    iae_slack: float  # move IAE with the observer <= the PID's x this
    load: float  # duty of the parked load step
    load_gain: float  # load IAE with the observer <= the PID's x this
    hold_band_x: float  # hold band = the PID's deadzone x this
    hold_cap_frac: float  # held push <= this x the identified friction

    @staticmethod
    def read(read, prefix):
        v = {f.name: read(f"{prefix}.{f.name}") for f in fields(ObserverGateSettings)}
        v["wo_ladder"] = tuple(float(x) for x in v["wo_ladder"])
        v["b0_errs"] = tuple(float(x) for x in v["b0_errs"])
        return ObserverGateSettings(**v)


class ObserverGate:
    """Example:
    offer = ObserverGate.check(model, gains, settings, gate_settings)
    offer["accepted"], offer["observer"]  # ObserverSettings for dynamic.yaml
    """

    @staticmethod
    def observer(model, wo, gs, b0_scale=1.0, hold_band=0.0):
        """ObserverSettings from the fit: b0 = K / tau, tau the fitted lag."""
        hold_cap = gs.hold_cap_frac * max(model.friction, 0.0) if hold_band > 0.0 else math.inf
        tau = max(model.tau, gs.tau_min)
        return ObserverSettings(
            b0=b0_scale * model.K / tau,
            tau=tau,
            wo=float(wo),
            out_limit=gs.out_limit,
            rate_limit=gs.rate_limit,
            hold_band=hold_band,
            hold_cap=hold_cap,
            ki_scale=gs.ki_scale,
        )

    @staticmethod
    def _checks(model, g, obs, s, label):
        v = MoveMetrics.verify(
            model,
            g,
            s.verify_amp,
            s.verify_hold,
            s.verify_rate,
            band_abs=s.verify_band_abs,
            observer=obs,
        )
        band = max(s.verify_band_abs, 0.05 * abs(s.verify_amp))
        absolute = s.overshoot_abs_max > 0.0
        over = v["overshoot"] * abs(s.verify_amp) if absolute else v["overshoot"]
        lim = s.overshoot_abs_max if absolute else s.overshoot_max
        reasons = []
        if over > lim:
            reasons.append(f"{label}: overshoot {over:.3f} > {lim}")
        if not v["settled"]:
            reasons.append(f"{label}: does not settle")
        if v["flips"] > 4 and v["ss_err"] >= band:
            reasons.append(f"{label}: oscillates ({v['flips']} sign changes)")
        if v["sat_frac"] >= 0.2:
            reasons.append(f"{label}: saturated {100 * v['sat_frac']:.0f} %")
        return reasons, v

    @staticmethod
    def check(model, g, s, gs):
        """-> dict(accepted, wo, observer, ki_scale, reasons, metrics)."""
        out = dict(accepted=False, wo=None, observer=None, ki_scale=gs.ki_scale, reasons=[])
        out["metrics"] = {}
        if model is None or not (model.K > 0.0) or not math.isfinite(model.tau):
            out["reasons"] = ["no usable model"]
            return out
        ge = dataclasses.replace(g, ki=g.ki * gs.ki_scale)
        hb = g.deadzone * gs.hold_band_x
        amp, rate = s.verify_amp, s.verify_rate
        base = MoveMetrics.verify(model, g, amp, s.verify_hold, rate, band_abs=s.verify_band_abs)
        pert, _ = GainGate.perturbed(model, s)
        check_hold = s.hold_jitter_max > 0
        base_jit = MoveMetrics.hold(model, g, amp, rate, s.hold_check_time) if check_hold else 0.0
        base_load = MoveMetrics.load(model, g, amp, rate, gs.load)
        last = None
        for wo in gs.wo_ladder:
            obs = ObserverGate.observer(model, wo, gs, hold_band=hb)
            reasons, v = ObserverGate._checks(model, ge, obs, s, "nominal")
            reasons += ObserverGate._checks(pert, ge, obs, s, "perturbed model")[0]
            for e in gs.b0_errs:
                wrong = ObserverGate.observer(model, wo, gs, e, hb)
                reasons += ObserverGate._checks(model, ge, wrong, s, f"b0 x{e:g}")[0]
            jit = 0.0
            if check_hold:
                jit = MoveMetrics.hold(model, ge, amp, rate, s.hold_check_time, observer=obs)
                if jit > max(s.hold_jitter_max, base_jit):
                    reasons.append(f"hunts when parked: {jit:.4f} > {s.hold_jitter_max}")
            if v["iae"] > gs.iae_slack * base["iae"]:
                reasons.append(
                    f"slower moves than the PID: IAE {v['iae']:.4f} vs {base['iae']:.4f}"
                )
            ld = MoveMetrics.load(model, ge, amp, rate, gs.load, observer=obs)
            if ld[1] > gs.load_gain * base_load[1]:
                reasons.append(f"no help against a load: IAE {ld[1]:.4f} vs {base_load[1]:.4f}")
            m = dict(
                pred_iae=v["iae"],
                pid_iae=base["iae"],
                pred_overshoot=v["overshoot"],
                pred_hold_jitter=jit,
                pid_hold_jitter=base_jit,
                pred_load_peak=ld[0],
                pid_load_peak=base_load[0],
                pred_load_iae=ld[1],
                pid_load_iae=base_load[1],
            )
            last = (wo, obs, reasons, m)
            if not reasons:
                break
        wo, obs, reasons, m = last
        out.update(accepted=not reasons, wo=wo, observer=obs, reasons=reasons, metrics=m)
        return out
