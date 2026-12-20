"""The joint names and the JointState codec."""

import math

import pytest
from builtin_interfaces.msg import Time
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg

pytestmark = pytest.mark.unit


def test_the_joints_are_steering_then_drive_in_wheel_order():
    assert JOINTS == STEER_JOINTS + DRIVE_JOINTS
    assert STEER_JOINTS[0] == "fl_steer" and DRIVE_JOINTS[-1] == "br_drive"


def test_joint_state_round_trip_drops_a_value_that_is_not_finite():
    msg = JointStateMsg.make(_stamp(), ["fl_steer", "fl_drive"], velocity=[0.5, math.nan])
    pos, vel, eff = JointStateMsg.to_dicts(msg)
    assert vel == {"fl_steer": 0.5} and pos == {} and eff == {}


def test_joint_state_refuses_a_list_of_the_wrong_length():
    with pytest.raises(ValueError, match="position"):
        JointStateMsg.make(_stamp(), ["fl_steer"], position=[0.0, 1.0])


def test_a_left_out_value_never_counts_as_usable():
    assert JointStateMsg.usable({"fl_steer": 0.0}, {}, ["fl_steer", "fl_drive"]) == ["fl_steer"]


def _stamp():
    return Time()
