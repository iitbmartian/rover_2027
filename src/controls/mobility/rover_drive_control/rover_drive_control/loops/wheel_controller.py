"""The eight wheel loops: four steering angle loops and four drive speed loops. No ROS.

Inputs and outputs are dicts by joint name, "fl_steer" or "fl_drive". The Unity project holds a
line for line port of this file and pid/pid.py.

A steering error is the plain difference of target and angle, never wrapped: the steering joints
have hard limits (the boards stop near +-130 deg), so the short way round through +-180 deg would
drive a wheel into its limit and hold it there. Both angles are within [-pi, pi].
"""

import math
from dataclasses import replace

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
    ):
        """per_joint_gains overrides the shared gains of single joints. With steer_release above
        zero, a wheel with a zero drive target rolls freely while its steering error is larger
        than that, so steering in place does not fight a locked wheel."""
        self.wheels = list(wheels)
        gains = self._gains(steer_gains, drive_gains, per_joint_gains)
        self.pids = {joint: Pid(g) for joint, g in gains.items()}
        self.cos_scaling = cos_scaling
        self.steer_release = steer_release
        self.drive_target = {}  # after cos scaling

    def _gains(self, steer, drive, per_joint):
        """{joint: its gains}."""
        own, out = per_joint or {}, {}
        for w in self.wheels:
            # not angular: the error must not wrap through the back (module docstring)
            out[f"{w}_steer"] = replace(own.get(f"{w}_steer", steer), angular=False)
            out[f"{w}_drive"] = own.get(f"{w}_drive", drive)
        return out

    def set_gains(self, steer_gains, drive_gains, per_joint_gains=None):
        """New gains while the loops run. Every loop keeps its integrator, which is an effort and
        so holds its size when ki changes."""
        for joint, gains in self._gains(steer_gains, drive_gains, per_joint_gains).items():
            self.pids[joint].g = gains

    def reset(self):
        for pid in self.pids.values():
            pid.reset()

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
            out[s] = self.pids[s].update(
                setpoints[s],
                positions[s],
                dt,
                measured_rate=velocities.get(s),
                setpoint_rate=rates.get(s, 0.0),
            )
            error = setpoints[s] - positions[s]  # not wrapped (module docstring)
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
            "joints": joints,
        }

    def status(self):
        """{joint: (error, effort, saturated)}."""
        return {j: (p.error, p.output, p.saturated) for j, p in self.pids.items()}
