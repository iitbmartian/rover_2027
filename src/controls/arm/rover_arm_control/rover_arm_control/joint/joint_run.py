"""arm/run_joint: one joint alone, at a speed or to an angle, for a time. No ROS."""

import math
from dataclasses import dataclass

from rover_arm_kinematics.path.trajectory import PathLimits, Trajectory

from rover_arm_control.motion.joint_view import NAMES
from rover_arm_control.motion.motion_run import MotionRun, SpeedPath


class RunRefused(Exception):
    """This run may not start; the text says why."""


@dataclass(frozen=True)
class RunRules:
    """What a run of one joint may ask for, from configs/arm/nodes/joint.yaml."""

    speed: float  # rad/s on the way to an angle, when the goal names none
    top_speed: float  # rad/s, a goal above it is refused
    acceleration: float  # rad/s^2
    time_limit: float  # s


class JointRun:
    """Makes the MotionRun of a rover_msgs/ArmJointRun goal. Holds no state.

    Example:
        run = JointRun.plan(goal, status, rules, times)      # RunRefused when it may not start
        run.step({goal.joint: status}, now)
    """

    @staticmethod
    def plan(goal, status, rules, times):
        """The MotionRun of the goal. status: the JointStatus of its joint."""
        if goal.joint not in NAMES:
            raise RunRefused(f"no joint '{goal.joint}', one of {', '.join(NAMES)}")
        if not 0.0 < goal.seconds <= rules.time_limit:
            raise RunRefused(f"seconds must be above 0 and at most {rules.time_limit}")
        if not abs(goal.speed) <= rules.top_speed:
            raise RunRefused(f"speed must be at most {rules.top_speed} rad/s")
        if len(goal.angle):
            return JointRun._to_angle(goal, status, rules, times)
        if goal.speed == 0.0:
            raise RunRefused("give a speed or an angle")
        path = SpeedPath(goal.speed, rules.acceleration, goal.seconds)
        return MotionRun((goal.joint,), path, times)

    @staticmethod
    def _to_angle(goal, status, rules, times):
        angle = float(goal.angle[0])
        if math.isnan(status.angle):
            raise RunRefused(f"the {goal.joint} has no angle: {status.reason or 'no data'}")
        if not status.lower <= angle <= status.upper:
            raise RunRefused(
                f"{angle} rad is outside the limits, {status.lower} to {status.upper} rad"
            )
        limits = PathLimits((abs(goal.speed) or rules.speed,), (rules.acceleration,))
        path = Trajectory.between((status.angle,), (angle,), limits)
        if path.duration > goal.seconds:
            raise RunRefused(f"the way takes {path.duration:.1f} s, more than seconds")
        return MotionRun((goal.joint,), path, times, hold=goal.seconds - path.duration)
