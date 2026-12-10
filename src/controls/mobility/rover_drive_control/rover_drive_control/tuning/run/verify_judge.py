"""The verification move on the rover, measured and judged against the gate's limits and against
the same move with the gains before (a plant that is rough by itself, terrain, fails any gains:
new gains that are no worse than the old ones pass)."""

import numpy as np

from rover_drive_control.tuning.checks.move_metrics import MoveMetrics
from rover_drive_control.tuning.model.signals import Signals


class VerifyJudge:
    """Example:
    m = VerifyJudge.measure(log, "fl_steer", settings, window, sp, ts, result)
    why = VerifyJudge.faults(m, settings, sigma)
    """

    @staticmethod
    def measure(log, j, s, window, sp, ts, result=None):
        """Metrics of the move for joint j, or None without data."""
        t0, _ = window
        ty, y = log.window(j, "y", *window)
        tu, u = log.window(j, "u", *window)
        if len(ty) < 20 or len(tu) < 20:
            return None
        grid = t0 + np.arange(len(sp)) * ts
        yg, ug = Signals.resample(ty, y, grid), Signals.resample(tu, u, grid)
        d = result.model.delay_steps if result is not None and result.model else 0
        i0, i1 = MoveMetrics.out_move(sp, s.verify_amp)
        i1 = min(len(sp), i1 + d)  # the feedback lags the setpoint by the identified delay
        out_limit = result.gains.out_limit if result is not None and result.gains else 1.0
        m = MoveMetrics.of(
            sp, yg, ug, ts, s.verify_amp, i0, i1, band_abs=s.verify_band_abs, out_limit=out_limit
        )
        at = np.nonzero(np.isclose(sp, s.verify_amp))[0]
        m["hold_jitter"] = MoveMetrics.hold_jitter(yg[at[0] : at[-1] + 1], ts)
        return m

    @staticmethod
    def limits(s):
        """(settling band, overshoot limit) in units."""
        band = max(s.verify_band_abs, 0.05 * abs(s.verify_amp))
        lim = (
            s.overshoot_abs_max if s.overshoot_abs_max > 0 else s.overshoot_max * abs(s.verify_amp)
        )
        return band, lim

    @staticmethod
    def faults(m, s, sigma):
        """(reasons to roll back, warnings). Parked hunting counts only when the sensor noise is
        far below its limit, and rolls back only at 3 x it (about one count of the steering
        encoder: that needs a deadzone, not other gains)."""
        band, lim = VerifyJudge.limits(s)
        over = m["overshoot"] * abs(s.verify_amp)
        why, warn = [], []
        if m["flips"] > 4 and m["ss_err"] >= band:
            why.append(f"oscillates ({m['flips']} sign changes, error {m['ss_err']:.3g})")
        if over > 1.5 * lim:
            why.append(f"overshoot {over:.3g} > 1.5 x {lim:.3g}")
        if m["ss_err"] > 1.5 * band:
            why.append(f"steady error {m['ss_err']:.3g} > 1.5 x band {band:.3g}")
        if m["sat_frac"] > 0.2:
            why.append(f"saturated {100 * m['sat_frac']:.0f} % of the move")
        jit = m["hold_jitter"]
        if s.hold_jitter_max > 0.0 and sigma * 20 < s.hold_jitter_max:
            if jit > 3.0 * s.hold_jitter_max:
                why.append(f"hunts when parked: back-and-forth {jit:.4f} > 3 x {s.hold_jitter_max}")
            elif jit > s.hold_jitter_max:
                warn.append(
                    f"parked back-and-forth {jit:.4f} rad exceeds {s.hold_jitter_max} (sensor "
                    "resolution? consider a larger steer deadzone)"
                )
        return why, warn

    @staticmethod
    def no_worse(m, b, s):
        """True when the new move is no worse than the baseline move b."""
        band, lim = VerifyJudge.limits(s)
        amp = abs(s.verify_amp)
        jit_ok = s.hold_jitter_max <= 0.0 or m["hold_jitter"] <= max(
            3.0 * s.hold_jitter_max, 1.2 * b["hold_jitter"]
        )
        return (
            m["iae"] <= 1.15 * b["iae"]
            and m["overshoot"] * amp <= max(1.5 * lim, 1.2 * b["overshoot"] * amp)
            and m["ss_err"] <= max(1.5 * band, 1.2 * b["ss_err"])
            and m["sat_frac"] <= max(0.2, 1.2 * b["sat_frac"])
            and jit_ok
        )
