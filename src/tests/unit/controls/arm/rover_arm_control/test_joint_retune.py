"""New tops and ramps of the arm while it moves: no axis jumps. No ROS."""

import pytest
from rover_arm_control.joint.joint_command import JointCommand
from rover_arm_control.joint.joint_parameters import JointParameterTable
from rover_node_kit.node.live_changes import START_ONLY

pytestmark = pytest.mark.unit
PUSHED = {"shoulder": 1.0}


def moving():
    command = JointCommand(ramp=1.0, stop_ramp=4.0)
    for _ in range(20):
        command.step(PUSHED, {"shoulder": 0.1}, dt=0.1)
    return command


def test_a_higher_top_is_reached_by_the_ramp():
    command = moving()
    command.retune(1.0, 4.0, {"shoulder": 0.1}, {"shoulder": 0.4})
    first = command.step(PUSHED, {"shoulder": 0.4}, dt=0.1)["shoulder"]
    assert first == pytest.approx(0.1 + 0.4 * 0.1)  # from 0.1 on, one step of the ramp
    for _ in range(20):
        last = command.step(PUSHED, {"shoulder": 0.4}, dt=0.1)["shoulder"]
    assert last == pytest.approx(0.4)


def test_a_lower_top_holds_at_once():
    command = moving()
    command.retune(1.0, 4.0, {"shoulder": 0.1}, {"shoulder": 0.05})
    assert command.step(PUSHED, {"shoulder": 0.05}, dt=0.1)["shoulder"] == pytest.approx(0.05)


def test_a_top_of_zero_stops_the_axis():
    command = moving()
    command.retune(1.0, 4.0, {"shoulder": 0.1}, {"shoulder": 0.0})
    assert command.step(PUSHED, {"shoulder": 0.0}, dt=0.1)["shoulder"] == 0.0


def test_the_way_the_wrist_turns_is_not_changed_while_running():
    table = JointParameterTable.build()
    assert START_ONLY in table.refusal({"pitch_same_way": True}, {})
    assert "above the largest" in table.refusal({"arm_speed_scale": 1.5}, {})
