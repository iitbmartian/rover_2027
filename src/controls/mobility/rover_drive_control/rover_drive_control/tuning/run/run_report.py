"""The report of a run: JSON, the raw samples (npz) and a candidate parameter file of the gains
that passed, for extra_params:= or the target's file."""

import datetime
import json
import os

import numpy as np

from rover_drive_control.tuning.run.fit_job import TUNED_FIELDS


class RunReport:
    """Example:
    path = RunReport.write(out_dir, domain, summary, run)  # run: the TuningRun
    """

    @staticmethod
    def write(out_dir, domain, summary, run):
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        base = os.path.join(out_dir, f"autotune_{domain}_{stamp}")

        def fields(g):
            return {f: float(getattr(g, f)) for f in TUNED_FIELDS}

        report = dict(
            summary=summary,
            domain=domain,
            time=stamp,
            apply=run.apply,
            verify=run.verify,
            noise=run.sigma,
            events=run.events,
            feedback_jitter_p95_s=run.jitter,
            gains_before={j: fields(g) for j, g in (run.gains0 or {}).items()},
            gains_active={j: fields(g) for j, g in run.applied.items()},
            joints={j: RunReport.result(r) for j, r in run.results.items()},
            k_slope_from_fit=list(run.k_slope),
            observer_steer=run.observer_offer,
        )
        with open(base + ".json", "w") as f:
            json.dump(report, f, indent=2, default=float)
        raw = {
            f"{j}/{k}": np.array(v, dtype=float).reshape(-1, 2)
            for j, sig in run.log.d.items()
            for k, v in sig.items()
        }
        raw["phases"] = np.array([[*w] for w in run.windows.values()], dtype=float).reshape(-1, 2)
        np.savez_compressed(base + ".npz", **raw)
        good = {j: r for j, r in run.results.items() if r.accepted}
        if good:
            with open(base + ".yaml", "w") as f:
                f.write(RunReport.candidate(stamp, domain, summary, run, good))
        return base + ".json"

    @staticmethod
    def result(r):
        g = None if r.gains is None else {f: float(getattr(r.gains, f)) for f in TUNED_FIELDS}
        metrics = {k: v for k, v in r.metrics.items() if isinstance(v, int | float | bool | str)}
        model = None if r.model is None else r.model.to_dict()
        return dict(
            accepted=r.accepted,
            kind=r.kind,
            tc_ratio=r.tc_ratio,
            reasons=list(r.reasons),
            model=model,
            gains=g,
            metrics=metrics,
        )

    @staticmethod
    def candidate(stamp, domain, summary, run, good):
        state = "the gate and the verification" if run.applied else "the gate (NOT applied)"
        lines = [
            f"# autotune {stamp}, domain {domain}: {summary}",
            f"# Gains per joint that passed {state}. Use with extra_params:=<this file>.",
            "wheel_controller:",
            "  ros__parameters:",
        ]
        for j, r in good.items():
            g, m = r.gains, r.model
            vals = ", ".join(f"{f}: {getattr(g, f):.6g}" for f in TUNED_FIELDS)
            lines.append(f"    {j}: {{{vals}}}  # K={m.K:.4g} tau={m.tau:.4g} delay={m.theta:.3f}")
        if run.k_slope[0] is not None:
            lines.append(
                f"    # slope_term.k_slope {run.k_slope[0]:.4g}, ROUGH ({run.k_slope[1]}); "
                "configs/mobility/nodes/dynamic.yaml, meaningless with the wheels in the air"
            )
        offer = run.observer_offer or {}
        if offer.get("suggested"):
            e = offer["suggested"]
            lines.append("    # steering observer passed its gate; observer.steer in dynamic.yaml:")
            lines.append("    # " + ", ".join(f"{k}: {v:.5g}" for k, v in e.items()))
        return "\n".join(lines) + "\n"
