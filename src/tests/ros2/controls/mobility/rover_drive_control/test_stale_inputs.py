"""Stale setpoints, lost joint_states, a drive joint without a speed, and the remote loop reset."""

import pytest
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.duration import Duration
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS
from rover_msgs.msg import DriveStatus
from rover_test_utils import wait_for
from test_nodes import Sink, build, enabled, feed, last_effort

pytestmark = pytest.mark.ros


def make(ros, **params):
    node = build(WheelControllerNode, **params)
    node.effort.publisher = Sink()
    node.state_output.publisher = Sink()
    if node.remote:
        node.remote_output.publisher = Sink()
    return node


@pytest.fixture
def controller(ros):
    node = make(ros)
    yield node
    node.destroy_node()


def go_stale(node):
    node.inputs.setpoint_time = node.get_clock().now() - Duration(seconds=2)


# M-12: setpoints stale, feedback fresh


def test_stale_setpoints_with_fresh_feedback_brake_a_moving_wheel(controller):
    feed(controller)
    last_effort(controller)
    controller.inputs.velocity.update({j: 2.0 for j in DRIVE_JOINTS})
    go_stale(controller)
    effort = last_effort(controller)
    assert controller.state == "braking_stale"
    assert all(u < 0.0 for u in effort[4:]), effort


def test_stale_setpoints_with_stale_feedback_still_cut_the_effort(controller):
    feed(controller)
    go_stale(controller)
    lose_joint_states(controller)
    assert last_effort(controller) == [0.0] * 8 and controller.state == "feedback_stale"


def test_setpoints_that_never_came_do_not_brake(controller):
    controller.inputs.feedback_time = controller.get_clock().now()
    assert last_effort(controller) == [0.0] * 8 and controller.state == "setpoints_stale"


def test_the_stale_brake_can_be_turned_off(ros):
    node = make(ros, stale_brake=False)
    try:
        feed(node)
        node.inputs.velocity.update({j: 2.0 for j in DRIVE_JOINTS})
        go_stale(node)
        assert last_effort(node) == [0.0] * 8 and node.state == "setpoints_stale"
    finally:
        node.destroy_node()


def test_the_loops_run_again_when_the_setpoints_return(controller):
    feed(controller)
    go_stale(controller)
    last_effort(controller)
    assert controller.state == "braking_stale"
    feed(controller)
    last_effort(controller)
    assert controller.state == "running"


def test_a_remote_controller_cuts_the_loops_on_stale_setpoints(ros):
    node = make(ros, remote=True)
    try:
        feed(node)
        go_stale(node)
        assert not enabled(node)  # the loops elsewhere have no stopped setpoint to hold
    finally:
        node.destroy_node()


# M-05: remote loops keep their integrators when braking ends


def test_a_remote_controller_drops_the_enable_so_the_loops_reset_after_braking(ros):
    node = make(ros, remote=True, remote_reset_time=0.2)
    try:
        feed(node)
        assert enabled(node)
        node.on_brake(True)
        assert enabled(node) and node.state == "braking"  # the brake is never cut
        node.on_brake(False)
        feed(node)
        assert not enabled(node) and node.state == "running"
        wait_for(lambda: (feed(node), enabled(node))[1], 2.0, "the enable after the reset window")
    finally:
        node.destroy_node()


# joint_states: none for feedback_timeout stops everything, one drive joint missing stops no wheel


def lose_joint_states(node):
    """The newest joint_states is older than the feedback timeout."""
    node.inputs.feedback_time = node.get_clock().now() - Duration(seconds=2)


def feed_without(node, joint, speed_setpoint=5.0):
    """A joint_states message that comes with every joint but `joint`."""
    feed(node, speed_setpoint=speed_setpoint)
    stamp = node.get_clock().now().to_msg()
    pos = {j: 0.0 for j in JOINTS[:4]}
    vel = {j: 0.0 for j in JOINTS if j != joint}
    node.on_feedback(pos, vel, stamp)


def reason(node):
    node.publish_state()
    return node.state_output.publisher.msgs[-1].reason


def test_no_joint_states_gives_zero_effort_on_every_joint_with_the_reason(controller):
    feed(controller)
    assert last_effort(controller)[4] > 0.0
    lose_joint_states(controller)
    assert last_effort(controller) == [0.0] * 8
    assert controller.state == "feedback_stale" and reason(controller) == "no_joint_states"


def test_the_loss_is_published_once_with_its_reason(controller):
    feed(controller)
    last_effort(controller)
    controller.state_output.publisher.msgs.clear()
    lose_joint_states(controller)
    last_effort(controller)
    sent = controller.state_output.publisher.msgs
    assert len(sent) == 1
    assert sent[0].state == DriveStatus.FEEDBACK_STALE and sent[0].reason == "no_joint_states"


def test_the_loops_wait_for_the_command_to_be_at_rest_after_a_loss(controller):
    feed(controller)
    last_effort(controller)
    lose_joint_states(controller)
    last_effort(controller)
    feed(controller)  # joint_states are back, the command still asks for speed
    assert last_effort(controller) == [0.0] * 8 and controller.state == "feedback_stale"
    assert "waiting" in reason(controller)
    feed(controller, speed_setpoint=0.0)  # at rest once
    last_effort(controller)
    assert controller.state == "running"
    feed(controller)  # and moves again
    assert last_effort(controller)[4] > 0.0 and controller.state == "running"


def test_nothing_waits_before_the_first_joint_states(controller):
    feed(controller)  # asked to move from the first message on: no loss, no wait
    assert last_effort(controller)[4] > 0.0 and controller.state == "running"


def test_a_missing_drive_joint_runs_on_its_feed_forward_alone(controller):
    feed(controller)
    last_effort(controller)
    feed_without(controller, "fl_drive")
    effort = last_effort(controller)
    kv = controller.ctl.pids["fl_drive"].g.kv
    assert controller.state == "running"
    assert effort[4] == pytest.approx(min(kv * 5.0, 1.0), rel=0.05) and effort[4] > 0.0
    assert all(u > 0.0 for u in effort[5:])  # the others keep their loops


def test_the_missing_drive_joint_is_named_and_cleared_when_it_is_back(controller):
    feed_without(controller, "br_drive")
    last_effort(controller)
    assert reason(controller).startswith("br_drive: no speed")
    feed(controller)
    last_effort(controller)
    assert reason(controller) == ""


def test_the_loop_of_a_wheel_without_speed_starts_again_from_a_fresh_integrator(controller):
    for _ in range(20):
        feed(controller, speed_setpoint=1.5)
        controller.step()
    wound_up = controller.ctl.pids["fl_drive"].integral
    assert wound_up > 0.0
    feed_without(controller, "fl_drive", speed_setpoint=1.5)
    controller.step()
    assert controller.ctl.pids["fl_drive"].integral == 0.0
    assert controller.ctl.pids["fr_drive"].integral >= wound_up * 0.99
    feed(controller, speed_setpoint=1.5)
    controller.step()
    assert 0.0 < controller.ctl.pids["fl_drive"].integral < wound_up


class Lines:
    """A logger that keeps what is said."""

    def __init__(self):
        self.everything = []

    @property
    def said(self):
        return [(level, text) for level, text in self.everything if "no speed" in text]

    def warn(self, text):
        self.everything.append(("warn", text))

    def info(self, text):
        self.everything.append(("info", text))


def test_a_drive_joint_without_speed_is_logged_once(controller):
    lines = Lines()
    controller.get_logger = lambda: lines
    feed_without(controller, "fl_drive")
    for _ in range(5):
        controller.step()
    assert [level for level, _ in lines.said] == ["warn"]
    assert "fl_drive" in lines.said[0][1]


def test_the_diagnostics_warn_with_the_drive_joint_without_speed(controller):
    controller.diagnostics.publisher = Sink()
    feed_without(controller, "fl_drive", speed_setpoint=0.5)  # a loop at its limit warns too
    controller.step()
    controller.publish_diagnostics()
    array = controller.diagnostics.publisher.msgs[-1]
    joints = {s.name: s for s in array.status}
    top = joints["mobility/controller"]
    assert top.level == DiagnosticStatus.WARN
    assert top.message.startswith("fl_drive: no speed")
    assert joints["mobility/fl_drive"].level == DiagnosticStatus.WARN
    assert joints["mobility/fr_drive"].level == DiagnosticStatus.OK


def test_a_brake_without_joint_states_cuts_the_effort(controller):
    feed(controller)
    controller.inputs.velocity.update({j: 2.0 for j in DRIVE_JOINTS})
    lose_joint_states(controller)
    controller.on_brake(True)
    assert last_effort(controller) == [0.0] * 8 and controller.state == "brake_cut"


def test_a_remote_controller_cuts_its_enable_when_joint_states_are_lost_not_for_a_missing_speed(
    ros,
):
    node = make(ros, remote=True)
    try:
        feed(node)
        assert enabled(node)
        feed_without(node, "fr_drive")
        assert enabled(node) and node.state == "running"
        lose_joint_states(node)
        assert not enabled(node) and node.state == "feedback_stale"
    finally:
        node.destroy_node()
