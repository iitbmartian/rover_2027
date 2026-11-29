"""The control law of explicit PID mode: eight independent joint loops, no ROS.

On top of each loop, two optional corrections, both off by default. Gang sync pulls each joint
toward the mean of the four, compared in a sign normalised frame because one wheel joint is mounted
mirrored. Chassis yaw damping adds the same torque to all steering joints against the body's yaw
rate.
"""

from dataclasses import dataclass

from rover_gazebo.pid import JointPID, rate_limit

STEER_JOINTS = ("FLE_joint", "FRE_joint", "BLE_joint", "BRE_joint")
WHEEL_JOINTS = ("FLD_joint", "FRD_joint", "BLD_joint", "BRD_joint")


@dataclass
class Gains:
    steer_kp: float = 60.0  # N m / rad
    steer_ki: float = 20.0  # N m / (rad s)
    steer_kd: float = 2.0  # N m / (rad/s)
    steer_max_effort: float = 60.0  # N m
    steer_max_effort_rate: float = 1.0e5  # N m/s, effectively off
    steer_sync_kp: float = 0.0  # N m / rad
    chassis_yaw_kd: float = 0.0  # N m / (rad/s)
    chassis_yaw_ki: float = 0.0  # N m / rad
    wheel_kp: float = 5.0  # N m / (rad/s)
    wheel_ki: float = 2.0  # N m / rad
    wheel_kd: float = 0.0  # N m / (rad/s^2), the signal is noisy
    wheel_max_effort: float = 60.0  # N m
    wheel_max_effort_rate: float = 1000.0  # N m/s
    wheel_sync_kp: float = 0.0  # N m / (rad/s)


class ExplicitPid:
    def __init__(self, steer_signs, drive_signs):
        self.steer_signs = steer_signs
        self.drive_signs = drive_signs
        self.reset()

    def reset(self):
        """Forget integrals and past efforts, so an earlier session cannot kick on re-entry."""
        self.steer_pid = {j: JointPID() for j in STEER_JOINTS}
        self.wheel_pid = {j: JointPID() for j in WHEEL_JOINTS}
        self.prev_steer = dict.fromkeys(STEER_JOINTS, 0.0)
        self.prev_wheel = dict.fromkeys(WHEEL_JOINTS, 0.0)
        self.yaw_integral = 0.0

    def _chassis_damping(self, yaw_rate, gains, dt):
        self.yaw_integral += yaw_rate * dt
        if gains.chassis_yaw_ki > 0.0:
            bound = gains.steer_max_effort / gains.chassis_yaw_ki
            self.yaw_integral = max(-bound, min(bound, self.yaw_integral))
        return -(gains.chassis_yaw_kd * yaw_rate + gains.chassis_yaw_ki * self.yaw_integral)

    def steer(self, targets, pos, vel, yaw_rate, gains, dt):
        """Steering torques toward the target angles, in the order of STEER_JOINTS."""
        damping = self._chassis_damping(yaw_rate, gains, dt)
        norm = [s * pos[j] for j, s in zip(STEER_JOINTS, self.steer_signs, strict=True)]
        mean = sum(norm) / len(norm)
        limit = gains.steer_max_effort
        out = []
        rows = zip(STEER_JOINTS, targets, self.steer_signs, norm, strict=True)
        for joint, target, sign, value in rows:
            raw = self.steer_pid[joint].step(
                target - pos[joint], vel[joint], dt,
                gains.steer_kp, gains.steer_ki, gains.steer_kd, limit, True,
            )  # fmt: skip
            sync = gains.steer_sync_kp * sign * (mean - value)
            combined = max(-limit, min(limit, raw + sync + damping))
            step = gains.steer_max_effort_rate * dt
            self.prev_steer[joint] = rate_limit(self.prev_steer[joint], combined, step)
            out.append(self.prev_steer[joint])
        return out

    def wheels(self, targets, vel, gains, dt):
        """Wheel torques toward the target speeds, in the order of WHEEL_JOINTS."""
        norm = [s * vel[j] for j, s in zip(WHEEL_JOINTS, self.drive_signs, strict=True)]
        mean = sum(norm) / len(norm)
        limit = gains.wheel_max_effort
        out = []
        rows = zip(WHEEL_JOINTS, targets, self.drive_signs, norm, strict=True)
        for joint, target, sign, value in rows:
            if target == 0.0:
                # a stopped wheel holds on P alone, or the four loops wind up against each other
                self.wheel_pid[joint].integral = 0.0
            raw = self.wheel_pid[joint].step(
                target - vel[joint], vel[joint], dt,
                gains.wheel_kp, gains.wheel_ki, gains.wheel_kd, limit, False,
            )  # fmt: skip
            sync = gains.wheel_sync_kp * sign * (mean - value)
            combined = max(-limit, min(limit, raw + sync))
            step = gains.wheel_max_effort_rate * dt
            self.prev_wheel[joint] = rate_limit(self.prev_wheel[joint], combined, step)
            out.append(self.prev_wheel[joint])
        return out
