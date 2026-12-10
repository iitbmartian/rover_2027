"""How a move, a parked hold and a load step go on the model: overshoot, settling, error, IAE,
oscillation, saturation."""

import math

import numpy as np

from rover_drive_control.tuning.checks.closed_loop import ClosedLoop
from rover_drive_control.tuning.model.excitation import Excitation


class MoveMetrics:
    """Example:
    worst = MoveMetrics.verify(model, gains, amp=0.3, hold=3.0, rate=1.0)
    worst["overshoot"], worst["settled"]
    """

    @staticmethod
    def of(sp, y, u, ts, target, start, end, band_rel=0.05, band_abs=0.0, out_limit=1.0):
        """The response to one move of the setpoint to target, samples [start, end)."""
        seg_y = np.asarray(y[start:end], float)
        seg_sp = np.asarray(sp[start:end], float)
        before = sp[start - 1] if start > 0 else 0.0
        step = abs(target - before) or abs(target) or 1.0
        sgn = 1.0 if target >= before else -1.0
        over = max(0.0, float(np.max(sgn * (seg_y - target)))) / step
        band = max(band_rel * step, band_abs)
        outside = np.nonzero(np.abs(seg_y - target) > band)[0]
        settle = (outside[-1] + 1) * ts if len(outside) else 0.0
        tail = seg_y[-max(1, int(0.5 / ts)) :]
        e = seg_y - target
        inside = np.nonzero(np.abs(e) <= band)[0]
        flips = 0
        if len(inside):  # sign changes of the error after it first enters the band
            big = e[inside[0] :][np.abs(e[inside[0] :]) > 0.5 * band]
            flips = int(np.sum(np.diff(np.sign(big)) != 0)) if len(big) > 1 else 0
        return dict(
            overshoot=over,
            settle=settle,
            ss_err=float(np.mean(np.abs(tail - target))),
            iae=float(np.sum(np.abs(seg_sp - seg_y)) * ts),
            flips=flips,
            sat_frac=float(np.mean(np.abs(np.asarray(u[start:end])) >= out_limit - 1e-3)),
            settled=bool(settle < (end - start) * ts - 0.25),
        )

    @staticmethod
    def verify(model, g, amp, hold, rate=math.inf, noise_std=0.0, band_abs=0.0, observer=None):
        """The verification move (0 -> amp -> 0) on the model, its out move; the worst of a start
        from rest and from a parked integral of +-friction."""
        sp, rt = Excitation.program(Excitation.verify_legs(amp, hold), model.Ts, rate)
        i0, i1 = MoveMetrics.out_move(sp, amp)
        starts = [0.0]
        if model.friction > 0.0:
            cap = g.hold_i_limit if g.hold_i_limit is not None else g.i_limit
            f = min(model.friction, cap)
            starts += [f, -f]
        worst = None
        for start in starts:
            y, u = ClosedLoop.simulate(model, g, sp, rt, noise_std, i0=start, observer=observer)
            m = MoveMetrics.of(
                sp, y, u, model.Ts, amp, i0, i1, band_abs=band_abs, out_limit=g.out_limit
            )
            m["y"], m["u"], m["sp"], m["i0"] = y, u, sp, start
            if worst is None:
                worst = m
                continue
            for k in ("overshoot", "settle", "ss_err", "iae", "flips", "sat_frac"):
                worst[k] = max(worst[k], m[k])
            worst["settled"] = worst["settled"] and m["settled"]
        return worst

    @staticmethod
    def out_move(sp, amp):
        """[first sample off 0, last sample at amp + 1) of a verify program."""
        sp = np.asarray(sp)
        at = np.nonzero(np.isclose(sp, amp))[0]
        return int(np.argmax(np.abs(sp) > 1e-12)), int(at[-1]) + 1

    @staticmethod
    def hold_jitter(y, ts, skip=1.0):
        """Back-and-forth travel after skip s: the whole path less the net change."""
        y = np.asarray(y, float)[int(skip / ts) :]
        if len(y) < 2:
            return 0.0
        return float(np.sum(np.abs(np.diff(y))) - abs(y[-1] - y[0]))

    @staticmethod
    def hold(model, g, amp, rate=math.inf, hold=5.0, observer=None):
        """Move to amp, stay parked for hold s -> back-and-forth (y units)."""
        sp, rt = Excitation.program([(0.0, 0.5), (amp, hold, rate)], model.Ts)
        y, _ = ClosedLoop.simulate(model, g, sp, rt, observer=observer)
        i = int(np.argmax(np.isclose(sp, amp)))
        return MoveMetrics.hold_jitter(y[i:], model.Ts)

    @staticmethod
    def load(model, g, amp, rate=math.inf, load=0.15, observer=None):
        """Parked at amp, a load step of `load` duty for 3 s -> (peak |error|, IAE)."""
        sp, rt = Excitation.program([(0.0, 0.5), (amp, 6.0, rate)], model.Ts)
        i = int(np.argmax(np.isclose(sp, amp))) + int(1.5 / model.Ts)
        ld = np.zeros(len(sp))
        ld[i : i + int(3.0 / model.Ts)] = load
        y, _ = ClosedLoop.simulate(model, g, sp, rt, observer=observer, load=ld)
        e = np.abs(np.asarray(sp)[i:] - y[i:])
        return float(e.max()), float(e.sum() * model.Ts)
