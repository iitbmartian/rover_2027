"""Input age and freshness, clamp and the JointState helpers."""

import math

import pytest
from rclpy.time import Time
from rover_msgs.msg import WheelModuleState
from rover_ros_utils.ages import age, fresh
from rover_ros_utils.feedback import make_wheel_feedback, wheel_feedback_to_dicts
from rover_ros_utils.numeric import clamp
from rover_ros_utils.rover_config import PLAUSIBLE_DEFAULTS, plausible_limits, rover_motors
from rover_ros_utils.topics import JOINTS, joint_state_to_dicts, make_joint_state
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.unit


def test_age_and_freshness():
    now, then = Time(seconds=10), Time(seconds=9.9)
    assert age(now, then) == pytest.approx(0.1)
    assert fresh(now, then, 0.2)
    assert not fresh(now, then, 0.05)
    assert not fresh(now, None, 1e9)


def test_a_time_in_the_future_is_not_fresh():
    # the clock jumped back
    assert not fresh(Time(seconds=1), Time(seconds=9), 100.0)


def test_joint_state_helpers_drop_values_that_are_not_finite():
    msg = JointState(name=["a", "b"], position=[1.0, math.nan], velocity=[math.inf, 2.0])
    assert joint_state_to_dicts(msg) == ({"a": 1.0}, {"b": 2.0}, {})


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_wheel_feedback_that_is_not_finite_never_counts_as_fresh(bad):
    both = WheelModuleState.STEER_VALID | WheelModuleState.DRIVE_VALID  # flagged valid anyway
    modules = [
        {"wheel": "fl", "flags": both, "steer_position": bad, "drive_velocity": 2.0},
        {"wheel": "fr", "flags": both, "steer_position": 0.5, "drive_velocity": bad},
    ]
    msg = make_wheel_feedback(Time().to_msg(), 0, 0, modules)
    pos, vel, fresh_joints = wheel_feedback_to_dicts(msg)
    assert pos == {"fr_steer": 0.5}
    assert vel == {"fl_drive": 2.0}
    assert fresh_joints == ["fl_drive", "fr_steer"]


def test_make_joint_state_checks_the_lengths():
    assert list(make_joint_state(Time().to_msg(), JOINTS, effort=[0.5] * 8).effort) == [0.5] * 8
    with pytest.raises(ValueError):
        make_joint_state(Time().to_msg(), JOINTS, effort=[0.5])


def test_clamp_limits_a_value_to_the_range():
    assert [clamp(v, -1.0, 1.0) for v in (-2.0, 0.5, 3.0)] == [-1.0, 0.5, 1.0]


def test_joint_state_helpers_drop_values_beyond_any_plausible_reading():
    msg = JointState(
        name=["a", "b", "c"],
        position=[1e308, 5e5, -2e9],
        velocity=[16.0, -1e30, 1e4],
    )
    # a drive wheel's angle accumulates, so a large angle is still a reading
    assert joint_state_to_dicts(msg) == ({"b": 5e5}, {"a": 16.0}, {})


@pytest.mark.parametrize("bad", [1e308, -1e308, 3.4e38, 1e30])
def test_absurd_wheel_feedback_never_counts_as_fresh(bad):
    flags = WheelModuleState.STEER_VALID | WheelModuleState.DRIVE_VALID
    module = {"wheel": "fl", "flags": flags, "steer_position": bad, "drive_velocity": bad}
    msg = make_wheel_feedback(Time().to_msg(), 0, 0, [{**module, "steer_velocity": bad}])
    assert wheel_feedback_to_dicts(msg) == ({}, {}, [])


def test_the_plausibility_bounds_have_one_home_and_the_same_default_in_code():
    assert rover_motors()["plausible"] == PLAUSIBLE_DEFAULTS
    assert plausible_limits() == PLAUSIBLE_DEFAULTS
