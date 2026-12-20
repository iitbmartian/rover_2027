"""The goals of arm/run_joint: which ones may run, and as what. No motion, no ROS graph."""

import math

import pytest
from rover_arm_control.joint.joint_run import JointRun, RunRefused, RunRules
from rover_arm_control.motion.joint_view import JointStatus
from rover_arm_control.motion.motion_run import MotionTimes
from rover_msgs.action import ArmJointRun

pytestmark = pytest.mark.unit

RULES = RunRules(speed=0.1, top_speed=0.5, acceleration=0.5, time_limit=60.0)
TIMES = MotionTimes(0.1, 2.0, 0.5, 1.0, 0.01)
THERE = JointStatus(0.2, 0.0, "rest", "", -2.0, 2.0)


def goal(**values):
    return ArmJointRun.Goal(**{"joint": "elbow", "seconds": 10.0, **values})


@pytest.mark.parametrize(
    "values, why",
    (
        ({"joint": "wrist", "speed": 0.1}, "no joint 'wrist'"),
        ({"speed": 0.1, "seconds": 0.0}, "seconds must be"),
        ({"speed": 0.1, "seconds": 61.0}, "seconds must be"),
        ({"speed": 0.1, "seconds": math.nan}, "seconds must be"),
        ({"speed": 0.6}, "speed must be at most"),
        ({"speed": math.nan}, "speed must be at most"),
        ({}, "give a speed or an angle"),
        ({"angle": [2.1]}, "outside the limits"),
        ({"angle": [math.nan]}, "outside the limits"),
        ({"angle": [1.9], "seconds": 3.0}, "more than seconds"),
    ),
)
def test_a_goal_that_may_not_run_says_why(values, why):
    with pytest.raises(RunRefused, match=why):
        JointRun.plan(goal(**values), THERE, RULES, TIMES)


def test_an_angle_needs_the_zero_and_a_speed_does_not():
    no_zero = JointStatus(math.nan, 0.0, "rest", "no zero")
    with pytest.raises(RunRefused, match="no angle: no zero"):
        JointRun.plan(goal(angle=[0.4]), no_zero, RULES, TIMES)
    assert JointRun.plan(goal(speed=-0.3), no_zero, RULES, TIMES).remaining == 10.0


def test_a_run_to_an_angle_lasts_its_whole_time():
    run = JointRun.plan(goal(angle=[0.5]), THERE, RULES, TIMES)
    assert run.remaining == pytest.approx(10.0)
