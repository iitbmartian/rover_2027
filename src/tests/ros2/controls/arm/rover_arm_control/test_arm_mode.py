"""arm_mode announces the arm mode and the modes on offer, and switches on arm/set_mode."""

import pytest
from rclpy.parameter import Parameter
from rover_arm_control.boards.arm_boards_node import ArmBoardsNode
from rover_arm_control.ik.arm_ik_node import ArmIkNode
from rover_arm_control.joint.arm_joint_control_node import ArmJointControlNode
from rover_arm_control.mode.arm_mode_node import ArmModeNode
from rover_arm_control.settings import PackageFiles
from rover_msgs.msg import ArmModes
from rover_msgs.srv import SetArmMode
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, wait_for
from std_msgs.msg import String

pytestmark = pytest.mark.ros

NODES = {
    "arm_mode": ArmModeNode,
    "arm_joint_control": ArmJointControlNode,
    "arm_ik": ArmIkNode,
    "arm_boards": ArmBoardsNode,
}


def build(name, **params):
    """A node with the package's files and names, and some values of its own."""
    overrides = [Parameter(k, value=v) for k, v in params.items()]
    return NODES[name](cli_args=PackageFiles().cli_args(name), parameter_overrides=overrides)


def modes_of(probe):
    return [m.data for m in probe.messages("arm/mode")]


def test_the_mode_and_the_modes_are_latched_at_start_for_a_late_listener(ros):
    node = build("arm_mode")
    probe = Probe("late_listener")
    probe.listen("arm/mode", String, LATCHED)
    probe.listen("arm/modes", ArmModes, LATCHED)
    with ros.running(node):
        with ros.running(probe):
            wait_for(lambda: probe.count("arm/modes") and probe.count("arm/mode"), 10, "both")
            assert list(probe.messages("arm/modes")[-1].modes) == ["joint", "ik"]
            assert modes_of(probe) == ["joint"]


def test_a_switch_is_answered_and_announced_again(ros):
    node = build("arm_mode")
    probe = Probe("mode_caller")
    probe.listen("arm/mode", String, LATCHED)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("arm/mode"), 10, "the mode at start")
        answer = probe.call(SetArmMode, "arm/set_mode", SetArmMode.Request(mode="ik"))
        assert (answer.success, answer.message) == (True, "arm mode ik")
        wait_for(lambda: modes_of(probe) == ["joint", "ik"], 10, "the new mode")


def test_a_refusal_keeps_the_mode_and_says_why(ros):
    node = build("arm_mode")
    probe = Probe("mode_caller")
    probe.listen("arm/mode", String, LATCHED)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("arm/mode"), 10, "the mode at start")
        answer = probe.call(SetArmMode, "arm/set_mode", SetArmMode.Request(mode="fly"))
        assert not answer.success
        assert answer.message == "unknown arm mode 'fly', not one of joint, ik"
        again = probe.call(SetArmMode, "arm/set_mode", SetArmMode.Request(mode="joint"))
        assert (again.success, again.message) == (True, "arm mode already joint")
        assert modes_of(probe) == ["joint"]


def test_a_start_mode_outside_the_modes_stops_the_start():
    with pytest.raises(ValueError, match="start mode 'cartesian'"):
        build("arm_mode", start_mode="cartesian")
