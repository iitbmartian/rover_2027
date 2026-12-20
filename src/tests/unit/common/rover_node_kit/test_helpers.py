"""Input age and freshness, clamp and the JointState helpers."""

import math

import pytest
from rclpy.time import Time
from rover_drive_joints.joint_names import JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.numbers import Numbers
from rover_node_kit.values.rover_values import PLAUSIBLE_DEFAULTS, RoverValues
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.unit


def test_age_and_freshness():
    now, then = Time(seconds=10), Time(seconds=9.9)
    assert Freshness.age(now, then) == pytest.approx(0.1)
    assert Freshness.fresh(now, then, 0.2)
    assert not Freshness.fresh(now, then, 0.05)
    assert not Freshness.fresh(now, None, 1e9)


def test_a_time_in_the_future_is_not_fresh():
    # the clock jumped back
    assert not Freshness.fresh(Time(seconds=1), Time(seconds=9), 100.0)


def test_joint_state_helpers_drop_values_that_are_not_finite():
    msg = JointState(name=["a", "b"], position=[1.0, math.nan], velocity=[math.inf, 2.0])
    assert JointStateMsg.to_dicts(msg) == ({"a": 1.0}, {"b": 2.0}, {})


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_joint_states_that_are_not_finite_never_count_as_fresh(bad):
    msg = JointState(
        name=["fl_steer", "fl_drive", "fr_steer", "fr_drive"],
        position=[bad, 0.0, 0.5, 0.0],
        velocity=[0.0, 2.0, 0.0, bad],
    )
    pos, vel, _ = JointStateMsg.to_dicts(msg)
    assert pos == {"fl_drive": 0.0, "fr_steer": 0.5, "fr_drive": 0.0}
    assert JointStateMsg.usable(pos, vel, msg.name) == ["fl_drive", "fr_steer"]


def test_make_joint_state_checks_the_lengths():
    assert list(JointStateMsg.make(Time().to_msg(), JOINTS, effort=[0.5] * 8).effort) == [0.5] * 8
    with pytest.raises(ValueError):
        JointStateMsg.make(Time().to_msg(), JOINTS, effort=[0.5])


def test_clamp_limits_a_value_to_the_range():
    assert [Numbers.clamp(v, -1.0, 1.0) for v in (-2.0, 0.5, 3.0)] == [-1.0, 0.5, 1.0]


def test_joint_state_helpers_drop_values_beyond_any_plausible_reading():
    msg = JointState(
        name=["a", "b", "c"],
        position=[1e308, 5e5, -2e9],
        velocity=[16.0, -1e30, 1e4],
    )
    # a drive wheel's angle accumulates, so a large angle is still a reading
    assert JointStateMsg.to_dicts(msg) == ({"b": 5e5}, {"a": 16.0}, {})


@pytest.mark.parametrize("bad", [1e308, -1e308, 3.4e38, 1e30])
def test_absurd_joint_states_never_count_as_fresh(bad):
    msg = JointState(name=["fl_steer", "fl_drive"], position=[bad, 0.0], velocity=[bad, bad])
    pos, vel, _ = JointStateMsg.to_dicts(msg)
    assert JointStateMsg.usable(pos, vel, msg.name) == []


def test_the_plausibility_bounds_have_one_home_and_the_same_default_in_code():
    assert RoverValues.motors()["plausible"] == PLAUSIBLE_DEFAULTS
    assert RoverValues.plausible_limits() == PLAUSIBLE_DEFAULTS


def test_the_footprint_is_a_copy_of_the_description_file():
    footprint = RoverValues.footprint()
    assert footprint["length"] > footprint["width"] > 0
    footprint["length"] = 0.0
    assert RoverValues.footprint()["length"] > 0
