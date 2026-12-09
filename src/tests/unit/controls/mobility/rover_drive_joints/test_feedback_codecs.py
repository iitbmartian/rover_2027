"""The joint names and the wheel feedback and JointState codecs."""

import math

import pytest
from builtin_interfaces.msg import Time
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_joints.messages.wheel_feedback_msg import WheelFeedbackMsg
from rover_msgs.msg import WheelModuleState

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


def test_wheel_feedback_keeps_only_the_modules_flagged_valid():
    modules = [
        {"wheel": "fl", "flags": WheelModuleState.STEER_VALID, "steer_position": 0.2},
        {"wheel": "fr", "flags": 0, "steer_position": 0.3},
    ]
    msg = WheelFeedbackMsg.make(_stamp(), 1, 7, modules)
    pos, vel, fresh = WheelFeedbackMsg.to_dicts(msg)
    assert pos == {"fl_steer": 0.2} and fresh == ["fl_steer"] and vel == {}


def test_wheel_feedback_without_modules_is_empty():
    msg = WheelFeedbackMsg.make(_stamp(), 1, 0, [])
    assert WheelFeedbackMsg.to_dicts(msg) == ({}, {}, [])


def test_a_left_out_value_never_counts_as_usable():
    assert WheelFeedbackMsg.usable({"fl_steer": 0.0}, {}, ["fl_steer", "fl_drive"]) == ["fl_steer"]


def _stamp():
    return Time()
