"""The eight wheel loops: four steering angle loops and four drive speed loops. No ROS.

Inputs and outputs are dicts by joint name, "fl_steer" or "fl_drive". The Unity project holds a
line for line port of this file and pid/pid.py.
"""

import math
from dataclasses import replace

from rover_drive_control.loops.steer_overrun import SteerOverrun
from rover_drive_control.pid.pid import Pid


class WheelController:
    """Owns one Pid per joint.

    Example:
        loops = WheelController(("fl",), PidGains(kp=3.0), PidGains(kp=0.3))
        effort = loops.update({"fl_steer": 0.1}, {"fl_steer": 0.0}, {}, 0.01)
    """

    def __init__(
        self,
        wheels,
        steer_gains,
        drive_gains,
        cos_scaling=True,
        per_joint_gains=None,
        steer_release=0.0,
        steer_limit=math.inf,
        steer_overrun=math.inf,
    ):
        """per_joint_gains overrides the shared gains of single joints. With steer_release above
        zero, a wheel with a zero drive target rolls freely while its steering error is larger
        than that, so steering in place does not fight a locked wheel.

        Every steering setpoint is held within [-steer_limit, steer_limit], and the steering error
        is the plain difference, not wrapped to the shortest way round. With the range under half
        a turn that way always passes through zero, so a wheel found past a limit comes back in
        from that limit and never turns through the side behind it. A wheel more than
        steer_overrun past the limit that still turns out gets no effort until reset, see
        loops/steer_overrun.py."""
        self.wheels = list(wheels)
        per_joint = per_joint_gains or {}
        self.pids = {}
        for w in self.wheels:
            steer = per_joint.get(f"{w}_steer", steer_gains)
            self.pids[f"{w}_steer"] = Pid(replace(steer, angular=False))
            self.pids[f"{w}_drive"] = Pid(per_joint.get(f"{w}_drive", drive_gains))
        self.cos_scaling = cos_scaling
        self.steer_release = steer_release
        self.steer_limit = steer_limit
        self.steer_overrun = steer_overrun
        self.overrun = SteerOverrun(steer_limit + steer_overrun)
        self.drive_target = {}  # after cos scaling

    def reset(self):
        """Fresh loops. A steering cut stays: only clear_cut ends it."""
        for pid in self.pids.values():
            pid.reset()

    def clear_cut(self):
        """End every steering cut, at a brake engage."""
        self.overrun.reset()

    def update(self, setpoints, positions, velocities, dt, setpoint_rates=None, stale=()):
        """setpoints: angle rad for steering, speed rad/s for drive. Returns {joint: u}.

        `stale` names the joints whose feedback is old. Each gets zero effort and a reset loop of
        its own, and the other loops go on. A stale steering joint also stops the drive loop of
        its wheel, which needs the steering angle, and a stale drive joint leaves its steering
        loop running."""
        rates = setpoint_rates or {}
        out = {}
        for w in self.wheels:
            s, d = f"{w}_steer", f"{w}_drive"
            if s in stale or not self._usable(setpoints, positions, s):
                # no usable steering measurement: no effort, and no state kept for later
                out[s] = out[d] = 0.0
                self.pids[s].reset()
                self.pids[d].reset()
                continue
            if self.overrun.judge(s, positions[s]):
                # past the range and still turning out: no effort on this wheel until reset
                out[s] = out[d] = 0.0
                self.pids[s].reset()
                self.pids[d].reset()
                continue
            aim = self._within_limit(setpoints[s])
            out[s] = self.pids[s].update(
                aim,
                positions[s],
                dt,
                measured_rate=velocities.get(s),
                setpoint_rate=rates.get(s, 0.0),
            )
            error = aim - positions[s]
            if not math.isfinite(error):
                out[d] = 0.0
                continue
            target = setpoints.get(d, 0.0)
            if self.cos_scaling:
                target *= max(0.0, math.cos(error))  # do not push while still turning
            self.drive_target[d] = target
            if self.steer_release > 0.0 and abs(target) < 1e-6 and abs(error) > self.steer_release:
                self.pids[d].reset()
                out[d] = 0.0
            elif d not in stale and math.isfinite(velocities.get(d, math.nan)):
                out[d] = self.pids[d].update(target, velocities[d], dt)
            else:
                out[d] = 0.0
                self.pids[d].reset()
        return out

    def _within_limit(self, angle):
        """angle held within the steering range. A value that is not finite stays as it is."""
        if not math.isfinite(angle):
            return angle
        return max(-self.steer_limit, min(self.steer_limit, angle))

    @staticmethod
    def _usable(setpoints, positions, steer):
        return steer in setpoints and math.isfinite(positions.get(steer, math.nan))

    def config(self):
        """The gains of every joint as plain values, for something else running the same loops.
        A hold_i_limit that is not set is -1."""
        joints = []
        for name, pid in self.pids.items():
            gains = dict(vars(pid.g))
            hold = gains["hold_i_limit"]
            gains["hold_i_limit"] = -1.0 if hold is None else float(hold)
            gains = {k: bool(v) if k == "angular" else float(v) for k, v in gains.items()}
            joints.append({**gains, "name": name})
        return {
            "cos_scaling": bool(self.cos_scaling),
            "steer_release": float(self.steer_release),
            "steer_limit": float(self.steer_limit),
            "steer_overrun": float(self.steer_overrun),
            "joints": joints,
        }

    def status(self):
        """{joint: (error, effort, saturated)}."""
        return {j: (p.error, p.output, p.saturated) for j, p in self.pids.items()}
