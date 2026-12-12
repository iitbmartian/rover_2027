"""The eight wheel loops: four steering angle loops and four drive speed loops. No ROS.

Inputs and outputs are dicts by joint name, "fl_steer" or "fl_drive". The Unity project holds a
line for line port of this file and pid/pid.py.
"""

import math
from dataclasses import replace

from rover_drive_kinematics.angles.wrap import Angles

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
        per_joint = per_joint_gains or {}
        self.pids = {}
        for w in self.wheels:
            steer = per_joint.get(f"{w}_steer", steer_gains)
            self.pids[f"{w}_steer"] = Pid(replace(steer, angular=True))
            self.pids[f"{w}_drive"] = Pid(per_joint.get(f"{w}_drive", drive_gains))
        self.cos_scaling = cos_scaling
        self.steer_release = steer_release
        self.drive_target = {}  # after cos scaling
        self.pre_post = {}  # TEMP debug

    def reset(self):
        for pid in self.pids.values():
            pid.reset()

    def update(
        self,
        setpoints,
        positions,
        velocities,
        dt,
        setpoint_rates=None,
        stale=(),
        added=None,
        windows=None,
        post=None,
    ):
        """setpoints: angle rad for steering, speed rad/s for drive. Returns {joint: u}.

        `added` ({joint: duty}) and `windows` ({joint: (low, high)}) come from the dynamic mode:
        a duty added before the clamp and a narrower duty window (Pid.update u_add and u_lim).
        `post(joint, u)` -> u runs on each drive loop's output after its PID (the safety filter's
        hard rule). Without them the loops are the plain PIDs.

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
                **self._extra(s, added, windows),
            )
            error = Angles.wrap(setpoints[s] - positions[s])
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
                out[d] = self.pids[d].update(
                    target, velocities[d], dt, **self._extra(d, added, windows)
                )
                self.pre_post[d] = out[d]  # TEMP debug
                if post is not None:
                    out[d] = post(d, out[d])
            else:
                out[d] = 0.0
                self.pids[d].reset()
        return out

    def set_gains(self, joint, gains):
        """New gains for one joint while running, without a jump (Pid.set_gains)."""
        self.pids[joint].set_gains(gains)

    def gains(self, joint):
        return self.pids[joint].g

    @staticmethod
    def _extra(joint, added, windows):
        """The dynamic mode's inputs of one joint, only those given."""
        extra = {}
        if added and joint in added:
            extra["u_add"] = added[joint]
        if windows and joint in windows:
            extra["u_lim"] = windows[joint]
        return extra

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
