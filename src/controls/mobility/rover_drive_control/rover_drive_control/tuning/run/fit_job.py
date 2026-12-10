"""The fits of a run, after the identification moves: per joint, or the drive in common mode
(mean duty -> mean speed of the four wheels, one gain set: the chassis couples them on the ground).
Then the consistency of the wheels' models, and a second chance for a joint refused only by its
upper gain bound when its model agrees with the other wheels and fits very well.
"""

import dataclasses

import numpy as np

from rover_drive_control.tuning.gate.gain_gate import GainGate
from rover_drive_control.tuning.gate.loop_tuner import KINDS, LoopTuner, TuneResult
from rover_drive_control.tuning.model.signals import Signals
from rover_drive_control.tuning.model.slope_gain import SlopeGain

TUNED_FIELDS = ("kp", "ki", "kd", "kv", "ks", "kr", "ref_delay", "ref_tau", "kf", "kf_band")
TUNED_FIELDS += ("sp_k", "sp_tau", "sp_delay")


class FitJob:
    """Example:
    job = FitJob(log, settings, kind_joints, gains0, sigma, ts, drive_common=True,
                 consistency_tol=0.3, wheel_radius=0.15)
    results = job.run(done_windows)
    """

    def __init__(self, log, settings, kind_joints, gains0, sigma, ts, drive_common, tol, radius):
        self.log, self.settings, self.kind_joints = log, settings, kind_joints
        self.gains0, self.sigma, self.ts = gains0, sigma, ts
        self.drive_common, self.tol, self.radius = drive_common, tol, radius
        self.inputs = {}  # joint -> (u, y, base, sigma, rate) on the grid
        self.notes = []  # (text, warning) for the status
        self.k_slope = (None, "no common mode fit")

    def run(self, windows):
        res = {}
        for loop, (t0, t1) in windows.items():
            s = self.settings[loop]
            if loop == "drive" and self.drive_common:
                res.update(self.drive_common_mode(s, t0, t1))
                continue
            for j in self.kind_joints[loop]:
                res[j] = self.joint(j, KINDS[loop], s, t0, t1)
        common = self.kind_joints["drive"] if self.drive_common else []
        per_joint = [r for j, r in res.items() if j not in common]
        flags = LoopTuner.consistency(per_joint, self.tol)
        for j, why in flags.items():
            res[j].accepted = False
            res[j].reasons.append(
                f"inconsistent with the other wheels: {why} (check this wheel's hardware)"
            )
        for r in per_joint:
            retry = self._relaxed(r, flags)
            if retry is not None:
                res[r.joint] = retry
        return res

    def _relaxed(self, r, flags):
        j = r.joint
        s = self.settings["steer" if j.endswith("_steer") else "drive"]
        if j in flags or r.accepted or r.model is None or j not in self.inputs:
            return None
        if r.model.r2 < s.r2_consistent or not GainGate.only_upper_bound_failed(r.reasons):
            return None
        u, y, base, sigma, rate = self.inputs[j]
        again = LoopTuner.tune(j, r.kind, u, y, base, GainGate.relaxed(s), sigma, rate)
        if not again.accepted:
            return None
        why = f"relaxed to {s.bound_hi_consistent:g} x (consistent with the other wheels, R2 "
        again.metrics["bound"] = why + f"{again.model.r2:.2f})"
        self.notes.append(
            (f"{j}: accepted with the relaxed gain bound ({again.metrics['bound']})", False)
        )
        return again

    def joint(self, j, kind, s, t0, t1):
        tu, u = self.log.window(j, "u", t0, t1)
        ty, y = self.log.window(j, "y", t0, t1)
        if len(tu) < 50 or len(ty) < 50:
            return TuneResult(
                joint=j, kind=kind, accepted=False, reasons=["too few logged samples"]
            )
        grid = Signals.grid(tu, ty, self.ts)
        ug, yg = Signals.resample(tu, u, grid), Signals.resample(ty, y, grid)
        rg = None
        if kind == "integrating":
            yg = np.unwrap(yg)
            tr, r = self.log.window(j, "r", t0, t1)
            if len(tr) >= 50:
                rg = Signals.resample(tr, r, grid)
        sigma = self.sigma.get(j, 0.0)
        self.inputs[j] = (ug, yg, self.gains0[j], sigma, rg)
        return LoopTuner.tune(j, kind, ug, yg, self.gains0[j], s, sigma, rg)

    def drive_common_mode(self, s, t0, t1):
        joints = self.kind_joints["drive"]
        series = {}
        for j in joints:
            tu, u = self.log.window(j, "u", t0, t1)
            ty, y = self.log.window(j, "y", t0, t1)
            if len(tu) < 50 or len(ty) < 50:
                why = [f"too few logged samples ({j})"]
                return {jj: TuneResult(jj, "fopdt", False, reasons=list(why)) for jj in joints}
            series[j] = (tu, u, ty, y)
        lo = max(max(v[0][0], v[2][0]) for v in series.values())
        hi = min(min(v[0][-1], v[2][-1]) for v in series.values())
        grid = np.arange(lo, hi, self.ts)
        uu = np.array([Signals.resample(v[0], v[1], grid) for v in series.values()])
        yy = np.array([Signals.resample(v[2], v[3], grid) for v in series.values()])
        u_mean, y_mean = uu.mean(axis=0), yy.mean(axis=0)
        fight = float(np.mean(np.abs(uu - u_mean), axis=1).max())
        sigma = float(np.mean([self.sigma.get(j, 0.0) for j in joints]))
        r = LoopTuner.tune(
            "drive (common mode)", "fopdt", u_mean, y_mean, self.gains0[joints[0]], s, sigma
        )
        r.metrics["wheel_duty_spread"] = fight
        if r.model is not None:
            self.k_slope = SlopeGain.from_fit(r.model.K, r.model.tau, self.radius, r.model.Ts)
            if self.k_slope[0] is not None:
                r.metrics["k_slope_from_fit"] = self.k_slope[0]
        if fight > 0.05:
            self.notes.append(
                (
                    f"drive wheels fight each other: duty spread up to {fight:.2f} around the mean "
                    "while turning together (independent integrators on a rigid chassis)",
                    True,
                )
            )
        out = {}
        for j in joints:
            rj = TuneResult(
                j, "fopdt", r.accepted, r.model, None, r.tc_ratio, list(r.reasons), dict(r.metrics)
            )
            if r.gains is not None:
                own = {f: getattr(r.gains, f) for f in TUNED_FIELDS}
                rj.gains = dataclasses.replace(self.gains0[j], **own)
            out[j] = rj
        return out
