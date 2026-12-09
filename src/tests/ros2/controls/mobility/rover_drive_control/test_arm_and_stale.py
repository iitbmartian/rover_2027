"""Arming with a live command, stale setpoints with fresh feedback, and the remote loop reset."""

import time

import pytest
from rclpy.duration import Duration
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from std_srvs.srv import SetBool
from test_nodes import Sink, build, enabled, feed, last_effort

pytestmark = pytest.mark.ros


def make(ros, **params):
    node = build(WheelControllerNode, **params)
    node.effort.publisher = Sink()
    if node.remote:
        node.remote_output.publisher = Sink()
    return node


@pytest.fixture
def disarmed(ros):
    node = make(ros)
    yield node
    node.destroy_node()


@pytest.fixture
def armed(ros):
    node = make(ros, auto_arm=True)
    yield node
    node.destroy_node()


def arm(node, value=True):
    return node.on_arm(SetBool.Request(data=value), SetBool.Response())


def go_stale(node):
    node.inputs.setpoint_time = node.get_clock().now() - Duration(seconds=2)


# M-06: arm with a live nonzero command


def test_arm_is_refused_while_the_wheel_setpoints_are_moving(disarmed):
    feed(disarmed, speed_setpoint=5.0)
    answer = arm(disarmed)
    assert not answer.success and not disarmed.armed
    assert "setpoint" in answer.message


def test_arm_is_accepted_at_standstill(disarmed):
    feed(disarmed, speed_setpoint=0.0)
    assert arm(disarmed).success and disarmed.armed


def test_arm_is_accepted_when_there_are_no_fresh_setpoints(disarmed):
    assert arm(disarmed).success
    disarmed.armed = False
    feed(disarmed, speed_setpoint=5.0)
    go_stale(disarmed)
    assert arm(disarmed).success and disarmed.armed


def test_disarm_is_always_accepted(armed):
    feed(armed, speed_setpoint=5.0)
    assert arm(armed, False).success and not armed.armed


def test_the_arm_limit_is_a_parameter(ros):
    node = make(ros, arm_max_speed=10.0)
    try:
        feed(node, speed_setpoint=5.0)
        assert arm(node).success
    finally:
        node.destroy_node()


# M-12: setpoints stale, feedback fresh


def test_stale_setpoints_with_fresh_feedback_brake_a_moving_wheel(armed):
    feed(armed)
    last_effort(armed)
    armed.inputs.velocity.update({j: 2.0 for j in DRIVE_JOINTS})
    go_stale(armed)
    effort = last_effort(armed)
    assert armed.state == "braking_stale"
    assert all(u < 0.0 for u in effort[4:]), effort


def test_stale_setpoints_with_stale_feedback_still_cut_the_effort(armed):
    feed(armed)
    go_stale(armed)
    armed.inputs.feedback_time = {}
    assert last_effort(armed) == [0.0] * 8 and armed.state == "feedback_stale"


def test_setpoints_that_never_came_do_not_brake(armed):
    armed.inputs.feedback_time = dict.fromkeys(JOINTS, armed.get_clock().now())
    assert last_effort(armed) == [0.0] * 8 and armed.state == "setpoints_stale"


def test_the_stale_brake_can_be_turned_off(ros):
    node = make(ros, auto_arm=True, stale_brake=False)
    try:
        feed(node)
        node.inputs.velocity.update({j: 2.0 for j in DRIVE_JOINTS})
        go_stale(node)
        assert last_effort(node) == [0.0] * 8 and node.state == "setpoints_stale"
    finally:
        node.destroy_node()


def test_the_loops_run_again_when_the_setpoints_return(armed):
    feed(armed)
    go_stale(armed)
    last_effort(armed)
    assert armed.state == "braking_stale"
    feed(armed)
    last_effort(armed)
    assert armed.state == "running"


def test_a_remote_controller_cuts_the_loops_on_stale_setpoints(ros):
    node = make(ros, auto_arm=True, remote=True)
    try:
        feed(node)
        go_stale(node)
        assert not enabled(node)  # the loops elsewhere have no stopped setpoint to hold
    finally:
        node.destroy_node()


# M-05: remote loops keep their integrators when braking ends


def test_a_remote_controller_drops_the_enable_so_the_loops_reset_after_braking(ros):
    node = make(ros, auto_arm=True, remote=True, remote_reset_time=0.2)
    try:
        feed(node)
        assert enabled(node)
        node.on_estop(True)
        assert enabled(node) and node.state == "braking"  # the brake is never cut
        node.on_estop(False)
        feed(node)
        assert not enabled(node) and node.state == "running"
        time.sleep(0.25)
        feed(node)
        assert enabled(node)
    finally:
        node.destroy_node()


# a lost wheel board on the real rover


def test_with_disarm_on_stale_a_lost_wheel_stops_the_drive_until_armed_again(ros):
    node = make(ros, auto_arm=True, disarm_on_stale=True)
    try:
        feed(node)
        node.inputs.velocity.update({j: 2.0 for j in DRIVE_JOINTS})
        del node.inputs.feedback_time["fl_drive"]
        assert last_effort(node) == [0.0] * 8 and not node.armed
        feed(node, speed_setpoint=0.0)  # the board is back
        assert last_effort(node) == [0.0] * 8 and node.state == "disarmed"
        assert arm(node).success
        feed(node)
        last_effort(node)
        assert node.state == "running"
    finally:
        node.destroy_node()


def test_without_disarm_on_stale_the_drive_stays_armed(ros):
    node = make(ros, auto_arm=True, disarm_on_stale=False)
    try:
        feed(node)
        node.inputs.feedback_time = {}
        last_effort(node)
        assert node.armed and node.state == "feedback_stale"
    finally:
        node.destroy_node()
