"""Duty settings and the feedback subscription read and check a node's parameters."""

import pytest
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rover_drive_adapter.command.duty_settings import DutySettings
from rover_drive_adapter.joints.joint_names import JOINTS
from rover_drive_adapter.messages.feedback_subscription import FeedbackSubscription

pytestmark = pytest.mark.ros


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def node_with(**values):
    overrides = [Parameter(k, value=v) for k, v in values.items()]
    return Node("duty_probe", parameter_overrides=overrides)


def test_defaults_are_read_and_stop_follows_start(ros):
    node = node_with()
    settings = DutySettings.read(node, 0.0, 1.0, 1e-3, None)
    assert settings == DutySettings(1.0, 0.0, 1e-3, 1e-3)
    deadbands, signs = settings.per_joint({j: {} for j in JOINTS}, dict.fromkeys(JOINTS, -1.0))
    assert set(deadbands.values()) == {0.0} and set(signs.values()) == {-1.0}
    node.destroy_node()


def test_a_deadband_at_max_duty_is_refused(ros):
    node = node_with(max_duty=0.4, deadband=0.5)
    with pytest.raises(ValueError, match="deadband"):
        DutySettings.read(node, 0.0, 1.0, 1e-3, None)
    node.destroy_node()


def test_an_unknown_feedback_kind_is_refused(ros):
    node = node_with(feedback_msg="nonsense")
    with pytest.raises(ValueError, match="feedback_msg"):
        FeedbackSubscription.create(node, lambda *a: None)
    node.destroy_node()
