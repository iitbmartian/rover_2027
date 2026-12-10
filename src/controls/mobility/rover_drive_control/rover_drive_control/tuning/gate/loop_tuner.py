"""fit -> SIMC -> gate for one joint, and the consistency of the wheels' models.

The candidates go from stiff to gentle (tc_ratios) and from a strong integral to a weak one
(ti_rules), in the order of the ladder; the first that passes every check is taken. Otherwise the
one that came closest (fewest failed checks, the gentlest on a tie) is reported with its reasons.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from rover_drive_control.tuning.gate.gain_gate import GainGate
from rover_drive_control.tuning.gate.simc_rules import SimcRules
from rover_drive_control.tuning.model.excitation import Excitation
from rover_drive_control.tuning.model.system_id import SystemId

KINDS = {"drive": "fopdt", "steer": "integrating"}


@dataclass
class TuneResult:
    joint: str
    kind: str
    accepted: bool
    model: object = None  # PlantModel
    gains: object = None  # PidGains
    tc_ratio: float = float("nan")
    reasons: list = field(default_factory=list)
    metrics: dict = field(default_factory=dict)


class LoopTuner:
    """Example:
    result = LoopTuner.tune("fl_drive", "fopdt", duty, speed, base_gains, settings, noise)
    """

    @staticmethod
    def tune(joint, kind, u, y, base, s, noise_sigma=0.0, rate=None):
        """u, y sampled at s.ts. kind: fopdt (drive) or integrating (steering)."""
        res = TuneResult(joint=joint, kind=kind, accepted=False)
        try:
            model = SystemId.fit(
                kind, u, y, s.ts, s.max_delay, friction_eps=s.friction_eps, rate=rate
            )
        except (ValueError, np.linalg.LinAlgError) as e:
            res.reasons = [f"fit failed: {e}"]
            return res
        res.model = model
        res.reasons = GainGate.model_problems(model, y, noise_sigma, s)
        if res.reasons:
            return res
        if s.ladder == "tc_first":
            order = [(t, r) for r in s.tc_ratios for t in s.ti_rules]
        else:
            order = [(t, r) for t in s.ti_rules for r in s.tc_ratios]
        closest = None
        for ti_rule, ratio in order:
            g = SimcRules.gains(model, base, s, ratio, ti_rule)
            reasons = GainGate.bound_problems(g, base, s)
            more, metrics = GainGate.evaluate(model, g, s)
            reasons += more
            metrics["ti_rule"] = ti_rule
            if closest is None or len(reasons) <= len(closest[2]):
                closest = (g, ratio, reasons, metrics)
            if not reasons:
                res.gains, res.tc_ratio, res.reasons, res.metrics = g, ratio, [], metrics
                res.accepted = True
                return res
        res.gains, res.tc_ratio, res.reasons, res.metrics = closest
        return res

    @staticmethod
    def consistency(results, tol=0.3):
        """{joint: reason} for wheels whose K, tau or delay is far from the median of their kind:
        usually a hardware problem."""
        flags = {}
        for kind in ("fopdt", "integrating"):
            rs = [r for r in results if r.kind == kind and r.model is not None and r.model.K > 0]
            if len(rs) < 3:
                continue
            for attr in ("K", "tau"):
                vals = np.array([getattr(r.model, attr) for r in rs])
                med = float(np.median(vals))
                for r, v in zip(rs, vals, strict=True):
                    if med > 0 and abs(v / med - 1.0) > tol:
                        text = f"{attr}={v:.3g} vs median {med:.3g} of the other wheels"
                        flags.setdefault(r.joint, []).append(text)
            th = np.array([r.model.theta for r in rs])
            med = float(np.median(th))
            for r, v in zip(rs, th, strict=True):
                if abs(v - med) > max(tol * med, 2 * r.model.Ts + 1e-9):
                    flags.setdefault(r.joint, []).append(f"delay={v:.3f} s vs median {med:.3f} s")
        return {j: "; ".join(v) for j, v in flags.items()}

    @staticmethod
    def excitation(loop, exc, ts):
        """(sp, sp_rate) of the identification run of one loop kind."""
        if loop == "drive":
            rate = float(exc.rate) or math.inf
            return Excitation.program(
                Excitation.drive_legs(exc.amps, exc.hold, exc.max_amp), ts, rate
            )
        legs = Excitation.steer_legs(exc.amps, exc.hold, exc.max_amp, exc.rates)
        return Excitation.program(legs, ts)

    @staticmethod
    def verification(s):
        legs = Excitation.verify_legs(s.verify_amp, s.verify_hold)
        return Excitation.program(legs, s.ts, s.verify_rate)
