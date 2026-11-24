"""Eight independent joint loops for explicit_pid mode. No ROS import.

Four steering joints are position loops and four wheel joints are velocity loops, each with its own
PID, so nothing assumes the four joints of a group move alike. Joint order is FL, FR, BL, BR.

Two optional terms are off by default because they were measured to add nothing once the steering
holds its angle: gang sync pulls each joint toward the average of its group, and chassis yaw damping
subtracts a share of the measured chassis yaw rate from every steering effort. Sync is computed in a
sign-normalised frame, a wheel mounted mirrored has the opposite raw sign even when in step.
"""

import math
from dataclasses import dataclass

from rover_gazebo.limits import clamp, ramp
from rover_gazebo.pid import JointPID


@dataclass
class PidGains:
    steer_kp: float = 60.0  # N m / rad
    steer_ki: float = 20.0  # N m / (rad s)
    steer_kd: float = 2.0  # N m / (rad/s), applied to the measured rate
    steer_max_effort: float = 60.0  # N m
    steer_max_effort_rate: float = 1.0e5  # N m/s, effectively off
    steer_sync_kp: float = 0.0  # N m / rad
    chassis_yaw_kd: float = 0.0  # N m / (rad/s) of chassis yaw rate
    chassis_yaw_ki: float = 0.0  # N m / rad of accumulated chassis yaw rate
    wheel_kp: float = 5.0  # N m / (rad/s)
    wheel_ki: float = 2.0  # N m / rad
    wheel_kd: float = 0.0  # N m / (rad/s^2), off, the signal is noisy
    wheel_max_effort: float = 60.0  # N m
    wheel_max_effort_rate: float = 1000.0  # N m/s
    wheel_sync_kp: float = 0.0  # N m / (rad/s)


class ExplicitPidController:
    def __init__(self, steer_signs, drive_signs, gains, dt):
        self.steer_signs = list(steer_signs)
        self.drive_signs = list(drive_signs)
        self.gains = gains
        self.dt = dt
        self.steer_pid = [JointPID() for _ in self.steer_signs]
        self.wheel_pid = [JointPID() for _ in self.drive_signs]
        self.prev_steer = [0.0] * len(self.steer_signs)
        self.prev_wheel = [0.0] * len(self.drive_signs)
        self.chassis_yaw_integral = 0.0
        # last good samples, so one bad reading does not command the joint to its limit
        self._steer_pos = [0.0] * 4
        self._steer_vel = [0.0] * 4
        self._wheel_vel = [0.0] * 4

    def reset(self):
        for pid in self.steer_pid + self.wheel_pid:
            pid.reset()
        self.prev_steer = [0.0] * len(self.steer_signs)
        self.prev_wheel = [0.0] * len(self.drive_signs)
        self.chassis_yaw_integral = 0.0

    @staticmethod
    def _good(new, old):
        return [n if math.isfinite(n) else o for n, o in zip(new, old, strict=True)]

    def step(self, steer_target, wheel_target, steer_pos, steer_vel, wheel_vel, chassis_yaw_rate):
        """Return (steer efforts, wheel efforts) in N m, order FL, FR, BL, BR."""
        g, dt = self.gains, self.dt
        self._steer_pos = self._good(steer_pos, self._steer_pos)
        self._steer_vel = self._good(steer_vel, self._steer_vel)
        self._wheel_vel = self._good(wheel_vel, self._wheel_vel)
        if not math.isfinite(chassis_yaw_rate):
            chassis_yaw_rate = 0.0
        s_rate = g.steer_max_effort_rate * dt
        w_rate = g.wheel_max_effort_rate * dt

        # Chassis yaw damping, the same for all four steering joints on purpose: the shared axis
        # convention that lets their reactions add up into a chassis rotation is also what gives
        # one shared correction real authority over it. Its integral is clamped so its own share
        # alone can never exceed the effort limit.
        self.chassis_yaw_integral += chassis_yaw_rate * dt
        if g.chassis_yaw_ki > 0.0:
            self.chassis_yaw_integral = clamp(
                self.chassis_yaw_integral, g.steer_max_effort / g.chassis_yaw_ki
            )
        chassis_damp = -(
            g.chassis_yaw_kd * chassis_yaw_rate + g.chassis_yaw_ki * self.chassis_yaw_integral
        )

        # Gang sync in a sign-normalised frame, converted back to each joint's own convention.
        norm_steer = [s * p for s, p in zip(self.steer_signs, self._steer_pos, strict=True)]
        norm_wheel = [s * v for s, v in zip(self.drive_signs, self._wheel_vel, strict=True)]
        avg_steer = sum(norm_steer) / len(norm_steer)
        avg_wheel = sum(norm_wheel) / len(norm_wheel)

        steer_effort = []
        for i, target in enumerate(steer_target):
            error = target - self._steer_pos[i]
            raw = self.steer_pid[i].step(
                error,
                self._steer_vel[i],
                dt,
                g.steer_kp,
                g.steer_ki,
                g.steer_kd,
                g.steer_max_effort,
                derivative_on_measurement=True,
            )
            sync = g.steer_sync_kp * self.steer_signs[i] * (avg_steer - norm_steer[i])
            combined = clamp(raw + sync + chassis_damp, g.steer_max_effort)
            self.prev_steer[i] = ramp(self.prev_steer[i], combined, s_rate)
            steer_effort.append(self.prev_steer[i])

        wheel_effort = []
        for i, target in enumerate(wheel_target):
            error = target - self._wheel_vel[i]
            if target == 0.0:
                # A stopped wheel holds on P alone. Left integrating, four independent loops
                # wind up against the suspension's small creep and squeeze the chassis.
                self.wheel_pid[i].integral = 0.0
            raw = self.wheel_pid[i].step(
                error,
                self._wheel_vel[i],
                dt,
                g.wheel_kp,
                g.wheel_ki,
                g.wheel_kd,
                g.wheel_max_effort,
                derivative_on_measurement=False,
            )
            sync = g.wheel_sync_kp * self.drive_signs[i] * (avg_wheel - norm_wheel[i])
            combined = clamp(raw + sync, g.wheel_max_effort)
            self.prev_wheel[i] = ramp(self.prev_wheel[i], combined, w_rate)
            wheel_effort.append(self.prev_wheel[i])
        return steer_effort, wheel_effort
