"""The latest setpoints and joint_states of the wheel loops, their age and the time step. No ROS.

Times are rclpy Time objects passed in by the caller.
"""

from dataclasses import dataclass

from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_node_kit.safety.freshness import Freshness


@dataclass(frozen=True)
class InputLimits:
    """How old the inputs may be, and the time step bounds, in s.

    Example:
        InputLimits(feedback_timeout=0.2, setpoint_timeout=0.3, period=0.01, max_dt=0.25)
    """

    feedback_timeout: float
    setpoint_timeout: float
    period: float  # the loop period
    max_dt: float  # largest step when the loops follow the feedback


class LoopInputs:
    """What the loops work on. Owned by one node, so no locking.

    Example:
        inputs = LoopInputs(InputLimits(0.2, 0.3, 0.01, 0.25))
        inputs.take_setpoints({"fl_steer": 0.0}, {}, now)
    """

    def __init__(self, limits):
        self.limits = limits
        self.setpoints, self.setpoint_rates, self.setpoint_time = {}, {}, None
        self.position, self.velocity = {}, {}
        self.feedback_time = None  # when the newest joint_states came
        self.stamp = None  # of the last feedback message, when it had one
        self.hold = {}  # the setpoints held while braking
        self._last_step = None  # s

    def take_setpoints(self, position, velocity, now):
        """Steering angles (rad) and rates, drive speeds (rad/s), by joint."""
        setpoints = {j: position[j] for j in STEER_JOINTS if j in position}
        setpoints.update({j: velocity[j] for j in DRIVE_JOINTS if j in velocity})
        self.setpoint_rates = {j: velocity[j] for j in STEER_JOINTS if j in velocity}
        self.setpoints, self.setpoint_time = setpoints, now

    def take_feedback(self, position, velocity, stamp, now):
        """The newest joint_states message: its finite values by joint, which replace the last
        message's, so a joint that is not in it is missing now."""
        self.position, self.velocity = dict(position), dict(velocity)
        self.feedback_time = now
        self.stamp = stamp if (stamp.sec or stamp.nanosec) else None

    def feedback_fresh(self, now):
        """True when joint_states came within the feedback timeout."""
        return Freshness.fresh(now, self.feedback_time, self.limits.feedback_timeout)

    def missing_speeds(self):
        """The drive joints without a speed in the newest message, in joint order."""
        return tuple(j for j in DRIVE_JOINTS if j not in self.velocity)

    def at_rest(self, rest_speed):
        """True when the drive setpoints ask for no more than rest_speed (rad/s), or none came."""
        return all(abs(self.setpoints.get(j, 0.0)) <= rest_speed for j in DRIVE_JOINTS)

    def setpoints_fresh(self, now):
        """True within the setpoint timeout."""
        return Freshness.fresh(now, self.setpoint_time, self.limits.setpoint_timeout)

    def start_hold(self):
        """Remember wheels stopped, steering where it is now."""
        self.hold = {j: self.position[j] for j in STEER_JOINTS if j in self.position}
        self.hold.update(dict.fromkeys(DRIVE_JOINTS, 0.0))

    def restart_clock(self):
        """The next step takes the loop period."""
        self._last_step = None

    def step_time(self, now):
        """The time step (s) from the feedback stamps, or from `now` without one."""
        if self.stamp is not None:
            seconds = self.stamp.sec + self.stamp.nanosec * 1e-9
        else:
            seconds = now.nanoseconds * 1e-9
        dt = self.limits.period
        if self._last_step is not None:
            dt = min(self.limits.max_dt, max(1e-3, seconds - self._last_step))
        self._last_step = seconds
        return dt
