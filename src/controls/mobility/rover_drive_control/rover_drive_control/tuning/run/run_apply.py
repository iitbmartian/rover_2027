"""The part of a tuning run after the fits: the baseline move, applying the gains on
wheel_controller, the verification move and the rollback of a loop kind that got worse."""

import numpy as np

from rover_drive_control.tuning.gate.loop_tuner import LoopTuner
from rover_drive_control.tuning.gate.observer_gate import ObserverGate
from rover_drive_control.tuning.run.verify_judge import VerifyJudge


class RunApply:
    """Steps of TuningRun, which they read and change."""

    @staticmethod
    def after_fit(run):
        if run.fit_error:
            return run.abort(f"fit crashed: {run.fit_error}")
        for text, warn in getattr(run, "fit_notes", []):
            run.status(text, warn)
        for j, r in run.results.items():
            m = r.model
            desc = "no model"
            if m is not None:
                desc = (
                    f"K={m.K:.3g} tau={m.tau * 1e3:.0f}ms delay={m.theta * 1e3:.0f}ms R2={m.r2:.2f}"
                )
            if r.accepted:
                g = r.gains
                run.status(
                    f"{j}: ACCEPT {desc} -> kp={g.kp:.4g} ki={g.ki:.4g} kd={g.kd:.4g} kv={g.kv:.4g}"
                    f" ks={g.ks:.4g} kr={g.kr:.4g} (tc_ratio {r.tc_ratio:g}, "
                    f"{r.metrics.get('ti_rule')}, Ms {r.metrics.get('ms', float('nan')):.2f})",
                    joint=j,
                )
            else:
                run.status(f"{j}: REJECT {desc}: {'; '.join(r.reasons)}", warn=True, joint=j)
        run.observer_offer = RunApply.observer_offer(run)
        accepted = {j: r.gains for j, r in run.results.items() if r.accepted}
        if not accepted:
            return run.finish("no joint passed the gate; gains unchanged")
        if not run.apply:
            return run.finish("apply: false -> gains NOT applied (identify only run)")
        run.pending_gains = accepted
        if run.verify and run.o.verify_baseline:
            run.baseline_queue = [
                lp for lp in ("drive", "steer") if RunApply._has(run, lp, accepted)
            ]
            return RunApply.baseline_next(run)
        RunApply.set_gains(run, accepted, "verify")

    @staticmethod
    def _has(run, lp, gains):
        return any(j in gains for j in run.kind_joints[lp])

    @staticmethod
    def baseline_next(run):
        if not run.baseline_queue:
            return RunApply.set_gains(run, run.pending_gains, "verify")
        lp = run.baseline_queue.pop(0)
        sp, rt = LoopTuner.verification(run.settings[lp])
        run.enter("settle", loop=lp, sp=sp, rt=rt, purpose="baseline")

    @staticmethod
    def set_gains(run, gains, then):
        run.swap = (run.io.set_gains(gains), gains, then)
        run.enter("applying")

    @staticmethod
    def applying(run):
        future, gains, then = run.swap
        if not future.done():
            if run.elapsed() > 5.0:
                run.abort("wheel_controller did not answer the gain change")
            return
        ok, why = future.result()
        if not ok:
            if then == "rolled_back":
                return run.finish(f"ROLLBACK FAILED: {why}", 1)
            return run.abort(f"wheel_controller did not take the gains: {why}")
        if then == "rolled_back":
            for j in gains:
                run.applied.pop(j, None)
            if run.aborting:
                return run.finish(run.aborting, 1)
            if run.rollback_note:
                return run.finish(run.rollback_note)
            return RunApply.verify_next(run)
        run.applied.update(gains)
        run.status(f"applied gains on {len(gains)} joints")
        if run.aborting:  # the abort arrived while the change was on its way
            return RunApply.rollback(run, list(run.applied), "abort")
        run.verify_queue = [lp for lp in ("drive", "steer") if RunApply._has(run, lp, gains)]
        RunApply.verify_next(run)

    @staticmethod
    def rollback(run, joints, reason, then_finish=None):
        if not joints:
            return run.finish(then_finish) if then_finish else None
        run.status(f"rolling back {sorted(joints)}: {reason}", warn=True)
        run.rollback_note = then_finish
        RunApply.set_gains(run, {j: run.gains0[j] for j in joints}, "rolled_back")

    @staticmethod
    def verify_next(run):
        if not run.verify or not run.verify_queue:
            return run.finish("done")
        lp = run.verify_queue.pop(0)
        sp, rt = LoopTuner.verification(run.settings[lp])
        run.enter("settle", loop=lp, sp=sp, rt=rt)

    @staticmethod
    def finish_baseline(run, lp, window):
        s = run.settings[lp]
        for j in run.kind_joints[lp]:
            if j not in run.pending_gains:
                continue
            m = VerifyJudge.measure(run.log, j, s, window, run.kw["sp"], run.o.ts)
            if m is not None:
                run.baseline[j] = m
                run.status(
                    f"baseline {j} (present gains): overshoot "
                    f"{m['overshoot'] * abs(s.verify_amp):.3g}"
                    f", steady error {m['ss_err']:.3g}, flips {m['flips']}, IAE {m['iae']:.3g}",
                    joint=j,
                )
        RunApply.baseline_next(run)

    @staticmethod
    def finish_verify(run, lp, window):
        s, failed = run.settings[lp], []
        for j in run.kind_joints[lp]:
            r = run.results.get(j)
            if r is None or not r.accepted or j not in run.applied:
                continue
            m = VerifyJudge.measure(run.log, j, s, window, run.kw["sp"], run.o.ts, r)
            if m is None:
                failed.append(j)
                r.reasons.append("verification failed: no data")
                continue
            r.metrics.update({f"real_{k}": v for k, v in m.items()})
            why, warn = VerifyJudge.faults(m, s, run.sigma.get(j, 0.0))
            for text in warn:
                run.status(f"{j}: {text}", warn=True, joint=j)
            b = run.baseline.get(j)
            if why and b is not None and VerifyJudge.no_worse(m, b, s):
                run.status(
                    f"verify {j}: misses the absolute limits ({'; '.join(why)}) but is no worse "
                    f"than the gains before (IAE {m['iae']:.3g} vs {b['iae']:.3g}): accepted",
                    warn=True,
                    joint=j,
                )
                r.metrics["verified"] = "no worse than the gains before"
                continue
            over = m["overshoot"] * abs(s.verify_amp)
            verdict = "FAIL: " + "; ".join(why) if why else "ok"
            run.status(
                f"verify {j}: overshoot {over:.3g}, steady error {m['ss_err']:.3g}, "
                f"flips {m['flips']} -> {verdict}",
                warn=bool(why),
                joint=j,
            )
            r.metrics["verified"] = not why
            if why:
                failed.append(j)
                r.reasons.append("verification failed: " + "; ".join(why))
        if not failed:
            return RunApply.verify_next(run)
        joints = [j for j in run.kind_joints[lp] if j in run.applied]
        for j in joints:
            run.results[j].accepted = False
        RunApply.rollback(run, joints, f"{lp} verification failed on {', '.join(failed)}")

    @staticmethod
    def observer_offer(run):
        """Whether the steering observer passes its gate on every steering joint; report only.
        One shared setting: the median b0 and tau, the slowest observer, the smallest hold cap."""
        if "steer" not in run.settings or not run.o.observer_gate:
            return None
        per, why = {}, []
        for j in run.kind_joints["steer"]:
            r = run.results.get(j)
            if r is None or not r.accepted or r.model is None:
                why.append(f"{j}: no accepted PID")
                continue
            check = ObserverGate.check(
                r.model, r.gains, run.settings["steer"], run.o.observer_settings
            )
            if not check["accepted"]:
                why.append(f"{j}: " + "; ".join(check["reasons"][:2]))
                continue
            per[j] = check["observer"]
        out = dict(suggested=None, why_not=why)
        if per and not why:
            v = list(per.values())
            out["suggested"] = dict(
                b0=float(np.median([x.b0 for x in v])),
                tau=float(np.median([x.tau for x in v])),
                wo=float(min(x.wo for x in v)),
                hold_band=float(min(x.hold_band for x in v)),
                hold_cap=float(min(x.hold_cap for x in v)),
                ki_scale=float(v[0].ki_scale),
            )
            run.status(f"steering observer passes its gate: {out['suggested']} (report only)")
        elif why:
            run.status("steering observer not suggested: " + " | ".join(why))
        return out
