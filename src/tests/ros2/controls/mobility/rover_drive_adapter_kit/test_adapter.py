"""The adapter base node: the effort watchdog, and which joints it publishes with what health."""

import math
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rover_drive_adapter_kit.adapter_node import AdapterNode
from rover_drive_joints.joint_names import JOINTS, STEER_JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_test_utils import file_overrides

pytestmark = pytest.mark.ros


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class Report:
    def __init__(self):
        self.rows, self.verdicts = [], []

    def publish(self, rows, verdict):
        self.rows.append(rows)
        self.verdicts.append(verdict)


MOCK = Path(get_package_share_directory("rover_fakes")) / "config" / "mock_drive.yaml"


def make(cls=AdapterNode, **kwargs):
    overrides = file_overrides("mock_adapter", MOCK)
    node = cls("test_adapter", parameter_overrides=overrides, **kwargs)
    node.joint_pub, node.health_report = Sink(), Report()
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


def fill(node, silent=()):
    """Every joint with a value and a fresh sample, except those in `silent` (no value)."""
    now = node.get_clock().now()
    for i, joint in enumerate(JOINTS):
        if joint in silent:
            continue
        if joint.endswith("steer"):
            node.pos[joint] = 0.1 * i
        node.vel[joint] = 1.0 + i
        node.src_time[joint] = now


def test_all_joints_with_values_are_published_and_the_top_row_says_so(ros):
    node = make()
    try:
        fill(node)
        node.drive_pos["fl_drive"] = 12.5
        node.publish_feedback()
        msg = node.joint_pub.msgs[-1]
        pos, _vel, _ = JointStateMsg.to_dicts(msg)
        assert sorted(msg.name) == sorted(JOINTS)
        assert pos["fl_drive"] == 12.5  # the wheel angle, for the robot model
        assert node.health_report.verdicts[-1].published
    finally:
        node.destroy_node()


def test_a_missing_drive_joint_is_left_out_and_the_message_still_goes(ros):
    node = make()
    try:
        fill(node, silent=("fl_drive",))
        node.publish_feedback()
        assert "fl_drive" not in node.joint_pub.msgs[-1].name
        assert set(STEER_JOINTS) <= set(node.joint_pub.msgs[-1].name)
        assert node.health_report.verdicts[-1].published
    finally:
        node.destroy_node()


def test_a_missing_steering_joint_stops_the_message_and_health_names_it(ros):
    node = make()
    try:
        fill(node, silent=("br_steer",))
        node.publish_feedback()
        assert node.joint_pub.msgs == []
        verdict = node.health_report.verdicts[-1]
        assert not verdict.published and verdict.held_back == ("br_steer",)
        assert node.health_report.rows[-1]["br_steer"].reason == "no_state"
    finally:
        node.destroy_node()


def test_the_message_comes_back_at_once_when_the_steering_joint_returns(ros):
    node = make()
    try:
        fill(node, silent=("br_steer",))
        node.publish_feedback()
        assert node.joint_pub.msgs == []
        fill(node)
        node.publish_feedback()
        assert len(node.joint_pub.msgs) == 1
    finally:
        node.destroy_node()


def test_a_stale_steering_joint_holds_the_message_back_but_a_stale_drive_joint_does_not(ros):
    node = make()
    try:
        fill(node)
        node.source_timeout = 0.5  # wide: a loaded machine must not make the other joints stale
        now = node.get_clock().now()
        for joint in JOINTS:
            node.src_time[joint] = now
        node.src_time["fl_drive"] = now - Duration(seconds=2.0)
        node.src_time["fl_steer"] = now - Duration(seconds=2.0)
        node.publish_feedback()
        assert node.joint_pub.msgs == []
        assert node.health_report.rows[-1]["fl_steer"].reason == "stale"
        node.src_time["fl_steer"] = node.get_clock().now()
        node.publish_feedback()
        assert "fl_drive" not in node.joint_pub.msgs[-1].name  # its sample is old: left out
    finally:
        node.destroy_node()


def test_the_joint_mapping_belongs_to_the_simulator_adapter_not_to_the_base(ros):
    overrides = file_overrides("mock_adapter", MOCK, **{"joints.fl_steer.sign": -1.0})
    with pytest.raises(ValueError, match="joints.fl_steer.sign"):
        AdapterNode("test_adapter", parameter_overrides=overrides)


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
