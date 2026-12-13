"""One tuning run, phase by phase. No ROS: the node gives an io object (now, publish, set_gains,
status, finish) and fills the sample log.

  wait      fresh feedback on the chosen wheels' joints (all 8 by default) and the drive running
  precheck  held still: the noise of every joint
  excite    the identification moves of each loop kind (drive first, steering held at 0)
  fit       per joint in a background thread while zero setpoints keep flowing
  settle    half a second parked before a baseline or verification move
  applying  the new gains set on wheel_controller, verified, or rolled back (run_apply.py)
Any abort (brake, the drive leaves running, stale feedback, tracking error or saturation beyond
the limits, the time cap) asks the brake node for the brake (every motor's effort cut), sends zero
setpoints, rolls back what was applied and ends with code 1.
"""

import math
import threading
from dataclasses import replace

import numpy as np

from rover_drive_control.tuning.gate.loop_tuner import LoopTuner
from rover_drive_control.tuning.run.fit_job import FitJob
from rover_drive_control.tuning.run.run_apply import RunApply


class TuningRun:
    """Example:
    run = TuningRun(io, log, options, settings, excitation, kind_joints)
    run.gains0 = gains_now; then run.tick() every Ts
    """

    GRACE = 1.0  # s of a stopped drive or stale feedback that the guard tolerates

    def __init__(self, io, log, o, settings, excitation, kind_joints):
        self.io, self.log, self.o = io, log, o
        self.settings, self.excitation, self.kind_joints = settings, excitation, kind_joints
        self.joints = [j for js in kind_joints.values() for j in js]
        self.apply, self.verify = o.apply, o.verify
        self.gains0 = None  # {joint: PidGains} before anything changed
        self.applied, self.results, self.sigma, self.windows = {}, {}, {}, {}
        self.events, self.baseline, self.pending_gains = [], {}, {}
        self.verify_queue, self.baseline_queue = [], []
        self.jitter, self.k_slope, self.observer_offer = 0.0, (None, "no fit"), None
        self.aborting = self.rollback_note = self.fit_error = self.exit_code = None
        self.running = self.brake = False
        self.t_start = io.now()
        self.enter("wait")

    def enter(self, phase, **kw):
        self.phase, self.t_phase, self.kw = phase, self.io.now(), kw
        self.sat_since, self.err_since = {}, {}
        self.down_since = None
        if phase != "wait":
            self.status(f"phase: {phase}")

    def status(self, text, warn=False, joint=""):
        self.events.append((round(self.io.now() - self.t_start, 2), text))
        self.io.status(text, warn, self.phase, joint)

    def elapsed(self):
        return self.io.now() - self.t_phase

    def tick(self):
        if self.exit_code is not None:
            return
        try:
            if not self.aborting and self.phase != "wait":
                if self.io.now() - self.t_start > self.o.max_duration:
                    return self.abort(f"time cap of {self.o.max_duration:.0f} s exceeded")
                if self.brake:
                    return self.abort("brake engaged")
            getattr(self, f"_{self.phase}")()
        except Exception as e:  # never leave unverified gains behind
            if self.aborting:
                return self.finish(f"{self.aborting}; then crashed: {e}", 1)
            self.abort(f"internal error in phase {self.phase}: {type(e).__name__}: {e}")

    def _wait(self):
        self.io.publish()  # zeros keep the controller's setpoints fresh
        if self.io.fresh() and self.running and self.gains0:
            self.t_start = self.io.now()  # the time cap counts from here
            self.enter("precheck")
        elif self.elapsed() > self.o.wait_timeout:
            self.abort(
                f"no feedback or drive not running after {self.o.wait_timeout:.0f} s "
                f"(running={self.running}, fresh={self.io.fresh()}, gains={bool(self.gains0)})"
            )

    def _precheck(self):
        self.io.publish()
        if not self.guard() or self.elapsed() < self.o.precheck_time:
            return
        t1 = self.io.now()
        t0 = t1 - self.o.precheck_time + 0.5
        for j in self.joints:
            _, y = self.log.window(j, "y", t0, t1)
            ys = np.unwrap(y) if j.endswith("_steer") else y
            self.sigma[j] = float(np.std(ys)) if len(y) > 5 else 0.0
        self.status("noise at rest: " + ", ".join(f"{j} {v:.4f}" for j, v in self.sigma.items()))
        self.next_id()

    def next_id(self):
        todo = [lp for lp in ("drive", "steer") if lp in self.o.loops and lp not in self.windows]
        if not todo:
            return self.start_fit()
        lp = todo[0]
        sp, rt = LoopTuner.excitation(lp, self.excitation[lp], self.o.ts)
        limit = float(self.excitation[lp].max_track_error)
        self.enter("excite", loop=lp, sp=sp, rt=rt, purpose="id", limit=limit)

    def _excite(self):
        lp, sp, rt = self.kw["loop"], self.kw["sp"], self.kw["rt"]
        k = int(self.elapsed() / self.o.ts)
        if k >= len(sp):
            self.io.publish()
            window, purpose = (self.t_phase, self.io.now()), self.kw["purpose"]
            if purpose == "id":
                self.windows[lp] = window
                return self.next_id()
            if purpose == "baseline":
                return RunApply.finish_baseline(self, lp, window)
            return RunApply.finish_verify(self, lp, window)
        joints = self.kind_joints[lp]
        val = {j: float(sp[k]) for j in joints}
        if lp == "drive":
            self.io.publish(drive=val)
        else:
            self.io.publish(steer=val, rate={j: float(rt[k]) for j in joints})
        self.guard(lp, val, self.kw["limit"])

    def guard(self, loop=None, sp=None, limit=None):
        """The abort conditions while the wheels move. False when it aborted."""
        now = self.io.now()
        # a short stall (the fit takes the processor for a second, Unity hitches) is not a fault:
        # abort when the drive has not been running, or the feedback has been stale, for over GRACE
        if (not self.running and self.elapsed() > 0.5) or not self.io.fresh():
            self.down_since = self.down_since if self.down_since is not None else now
            if now - self.down_since > self.GRACE:
                self.abort(
                    "the drive is not running" if not self.running else "feedback went stale"
                )
                return False
        else:
            self.down_since = None
        for j in self.kind_joints[loop] if loop else self.joints:
            if abs(self.log.last(j, "u")) >= 0.98:
                self.sat_since.setdefault(j, now)
                if now - self.sat_since[j] > self.o.sat_abort_time:
                    self.abort(f"{j} saturated for > {self.o.sat_abort_time} s")
                    return False
            else:
                self.sat_since.pop(j, None)
            if sp is None or not self.log.d[j]["y"]:
                continue
            e = sp[j] - self.log.last(j, "y")
            e = abs(math.remainder(e, 2 * math.pi)) if loop == "steer" else abs(e)
            if e <= limit:
                self.err_since.pop(j, None)
                continue
            self.err_since.setdefault(j, now)
            if now - self.err_since[j] > 0.5:
                self.abort(f"{j} tracking error {e:.2f} > {limit} for > 0.5 s")
                return False
        return True

    def start_fit(self):
        self.enter("fit")
        self.fit_thread = threading.Thread(target=self._fits, daemon=True)
        self.fit_thread.start()

    def _fits(self):
        try:
            self.jitter = self.log.jitter(list(self.windows.values()))
            settings = {k: replace(s, jitter=self.jitter) for k, s in self.settings.items()}
            job = FitJob(
                self.log,
                settings,
                self.kind_joints,
                self.gains0,
                self.sigma,
                self.o.ts,
                self.o.drive_common,
                self.o.consistency_tol,
                self.o.wheel_radius,
            )
            self.results = job.run(self.windows)
            self.k_slope, self.fit_notes = job.k_slope, job.notes
        except Exception as e:  # reported, then aborted from the timer
            self.fit_error = f"{type(e).__name__}: {e}"

    def _fit(self):
        self.io.publish()
        if not self.fit_thread.is_alive():
            RunApply.after_fit(self)

    def _settle(self):
        self.io.publish()
        if self.guard() and self.elapsed() >= 0.5:
            lp = self.kw["loop"]
            limit = float(self.excitation[lp].max_track_error)
            self.enter(
                "excite",
                loop=lp,
                sp=self.kw["sp"],
                rt=self.kw["rt"],
                purpose=self.kw.get("purpose", "verify"),
                limit=limit,
            )

    def _applying(self):
        self.io.publish()
        RunApply.applying(self)

    def abort(self, reason):
        if self.exit_code is not None or self.aborting:
            return
        self.status(f"ABORT: {reason}", warn=True)
        self.aborting = f"aborted: {reason}"
        self.io.publish()
        if not self.brake:  # a person's brake is already on; any other abort asks for it
            self.io.request_brake()
        if self.phase == "applying":
            return  # applying rolls back once the change has landed
        if self.applied:
            RunApply.rollback(self, list(self.applied), "abort")
        else:
            self.finish(self.aborting, 1)

    def finish(self, summary, code=0):
        self.io.publish()
        self.exit_code = code
        self.io.finish(summary, code)
