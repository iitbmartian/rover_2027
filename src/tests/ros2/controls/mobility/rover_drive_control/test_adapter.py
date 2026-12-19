"""The adapter base node, the feedback message round trip and the brake subscription."""

import math
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_drive_control.boards.adapter_node import AdapterNode
from rover_drive_joints.joint_names import JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_joints.messages.wheel_feedback_msg import WheelFeedbackMsg
from rover_msgs.msg import WheelFeedback, WheelModuleState
from rover_test_utils import file_overrides

pytestmark = pytest.mark.ros


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class Health(AdapterNode):
    def module_health(self, wheel):
        return (wheel != "fr", True, wheel == "bl")


MOCK = Path(get_package_share_directory("rover_fakes")) / "config" / "mock_drive.yaml"


def make(cls=AdapterNode, **kwargs):
    overrides = file_overrides("wheel_boards", MOCK)
    node = cls("test_adapter", parameter_overrides=overrides, **kwargs)
    node.feedback_pub, node.joint_pub = Sink(), Sink()
    return node


def effort(node, values, names=JOINTS):
    node.on_effort(JointStateMsg.make(node.get_clock().now().to_msg(), names, effort=values))


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_an_effort_that_is_not_finite_gives_zero_not_the_last_effort(ros, bad):
    node = make()
    try:
        effort(node, [0.8] * 8)
        effort(node, [bad] * 8)
        assert node.current_effort() == dict.fromkeys(JOINTS, 0.0)
    finally:
        node.destroy_node()


def test_the_watchdog_zeroes_the_effort_when_the_controller_goes_quiet(ros):
    node = make()
    try:
        assert set(node.current_effort().values()) == {0.0}
        effort(node, [2.0] * 8)
        assert set(node.current_effort().values()) == {1.0}  # clamped
        node.effort_timeout = -1.0
        assert set(node.current_effort().values()) == {0.0}
    finally:
        node.destroy_node()


def test_feedback_and_its_mirror_carry_the_same_values_and_flags(ros):
    node = make(Health)
    try:
        for i, joint in enumerate(JOINTS):
            if joint.endswith("steer"):
                node.pos[joint] = 0.1 * i
            node.vel[joint] = 1.0 + i
        node.drive_pos["fl_drive"] = 12.5
        node.mark_new(["fl_steer", "fl_drive"])
        node.publish_feedback()
        feedback, mirror = node.feedback_pub.msgs[-1], node.joint_pub.msgs[-1]
        assert feedback.header.stamp == mirror.header.stamp
        pos, vel, present = WheelFeedbackMsg.to_dicts(feedback)
        mirror_pos, mirror_vel, _ = JointStateMsg.to_dicts(mirror)
        assert mirror_pos.pop("fl_drive") == 12.5  # the wheel angle, for the robot model
        assert (pos, vel, sorted(present)) == (mirror_pos, mirror_vel, sorted(mirror.name))
        modules = {m.wheel: m for m in feedback.modules}
        m = WheelModuleState
        assert modules["fl"].flags & m.STEER_NEW and modules["fl"].flags & m.MAG_OK
        assert not modules["fr"].flags & m.MAG_OK
        assert modules["bl"].flags & m.LIMIT_SWITCH
        assert modules["fl"].drive_position == 12.5
        assert math.isnan(modules["fr"].drive_position)
    finally:
        node.destroy_node()


def test_a_silent_source_joint_is_left_out(ros):
    node = make()
    try:
        node.vel["fl_drive"] = 1.0
        node.src_time["fl_drive"] = node.get_clock().now()
        node.publish_feedback()
        assert node.joint_pub.msgs[-1].name == ["fl_drive"]
        node.source_timeout = 1e-9
        node.publish_feedback()
        assert len(node.joint_pub.msgs) == 1
    finally:
        node.destroy_node()


def test_the_joint_mapping_belongs_to_the_emulator_not_to_the_adapter(ros):
    overrides = file_overrides("wheel_boards", MOCK, **{"joints.fl_steer.sign": -1.0})
    with pytest.raises(ValueError, match="joints.fl_steer.sign"):
        AdapterNode("test_adapter", parameter_overrides=overrides)


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_a_value_that_is_not_finite_never_counts_as_fresh(bad):
    flags = WheelModuleState.STEER_VALID | WheelModuleState.DRIVE_VALID
    stamp = WheelFeedback().header.stamp
    msg = WheelFeedbackMsg.make(
        stamp, 0, 0, [{"wheel": "fl", "flags": flags, "steer_position": bad, "drive_velocity": bad}]
    )
    assert WheelFeedbackMsg.to_dicts(msg) == ({}, {}, [])


def test_an_effort_names_only_the_joints_it_refreshes(ros):
    node = make()
    node.effort_timeout = 0.05
    try:
        effort(node, [0.8] * 8)
        time.sleep(0.1)
        effort(node, [0.5], names=["fl_drive"])
        want = dict.fromkeys(JOINTS, 0.0)
        want["fl_drive"] = 0.5
        assert node.current_effort() == want  # the others kept their own age and lapsed
    finally:
        node.destroy_node()
