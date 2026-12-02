"""The adapter base node, the feedback message round trip and the e-stop subscription."""

import math
import time

import pytest
from rover_drive_io.adapter import AdapterNode
from rover_drive_io.estop import subscribe_estop
from rover_drive_io.feedback import make_wheel_feedback, wheel_feedback_to_dicts
from rover_drive_io.topics import ESTOP, JOINTS, joint_state_to_dicts, make_joint_state
from rover_msgs.msg import WheelFeedback, WheelModuleState
from rover_ros_utils.qos import LATCHED
from rover_test_utils import Probe, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class Health(AdapterNode):
    def module_health(self, wheel):
        return (wheel != "fr", True, wheel == "bl")


def make(cls=AdapterNode, **kwargs):
    node = cls("test_adapter", **kwargs)
    node.feedback_pub, node.joint_pub = Sink(), Sink()
    return node


def effort(node, values, names=JOINTS):
    node.on_effort(make_joint_state(node.get_clock().now().to_msg(), names, effort=values))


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
        pos, vel, present = wheel_feedback_to_dicts(feedback)
        mirror_pos, mirror_vel, _ = joint_state_to_dicts(mirror)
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
        node.ingest("joint_states", JointState(name=["fl_drive"], velocity=[1.0]))
        node.publish_feedback()
        assert node.joint_pub.msgs[-1].name == ["fl_drive"]
        node.source_timeout = 1e-9
        node.publish_feedback()
        assert len(node.joint_pub.msgs) == 1
    finally:
        node.destroy_node()


def test_joint_defaults_and_parameters_map_the_source(ros):
    node = make(joint_defaults={"fl_steer": {"name": "FLE", "sign": -1.0}})
    try:
        node.ingest("joint_states", JointState(name=["FLE"], position=[0.4]))
        assert node.pos == {"fl_steer": -0.4}
    finally:
        node.destroy_node()


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_a_value_that_is_not_finite_never_counts_as_fresh(bad):
    flags = WheelModuleState.STEER_VALID | WheelModuleState.DRIVE_VALID
    stamp = WheelFeedback().header.stamp
    msg = make_wheel_feedback(
        stamp, 0, 0, [{"wheel": "fl", "flags": flags, "steer_position": bad, "drive_velocity": bad}]
    )
    assert wheel_feedback_to_dicts(msg) == ({}, {}, [])


@pytest.mark.parametrize("qos", [10, LATCHED])
def test_the_estop_is_heard_from_live_and_latched_publishers(ros, qos):
    sender = Probe("sender")
    publisher = sender.create_publisher(Bool, ESTOP, qos)
    with ros.running(sender):
        if qos is LATCHED:
            publisher.publish(Bool(data=True))  # before anyone listens
        listener, heard = Probe("listener"), []
        subscribe_estop(listener, heard.append)
        with ros.running(listener):
            matched = 2 if qos is LATCHED else 1  # the latched one cannot match a live publisher
            wait_for(lambda: publisher.get_subscription_count() >= matched, 10, "subscriptions")
            if qos is not LATCHED:
                publisher.publish(Bool(data=True))
            wait_for(lambda: heard and heard[-1] is True, 10, "the e-stop")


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
