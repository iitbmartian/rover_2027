"""Stale setpoints with fresh feedback, a lost wheel board, and the remote loop reset."""

import pytest
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.duration import Duration
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS
from rover_msgs.msg import DriveState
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
    controller.inputs.feedback_time = {}
    assert last_effort(controller) == [0.0] * 8 and controller.state == "feedback_stale"


def test_setpoints_that_never_came_do_not_brake(controller):
    controller.inputs.feedback_time = dict.fromkeys(JOINTS, controller.get_clock().now())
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
        node.on_estop(True)
        assert enabled(node) and node.state == "braking"  # the brake is never cut
        node.on_estop(False)
        feed(node)
        assert not enabled(node) and node.state == "running"
        wait_for(lambda: (feed(node), enabled(node))[1], 2.0, "the enable after the reset window")
    finally:
        node.destroy_node()


# feedback judged per wheel: a lost wheel board stops that wheel alone, and it runs again alone


def lose(node, wheel):
    """Both joints of the wheel had feedback and it is now older than the timeout. A joint that
    never reported is another case: it is named "no feedback yet", not "for <age> s"."""
    old = node.get_clock().now() - Duration(seconds=2)
    for joint in (f"{wheel}_steer", f"{wheel}_drive"):
        node.inputs.feedback_time[joint] = old


def reason(node):
    node.publish_state()
    return node.state_output.publisher.msgs[-1].reason


def test_one_lost_wheel_stops_alone_and_the_others_keep_their_effort(controller):
    feed(controller)
    healthy = last_effort(controller)
    lose(controller, "fl")
    effort = last_effort(controller)
    assert controller.state == "running"
    assert effort[0] == 0.0 and effort[4] == 0.0  # fl_steer, fl_drive
    # the drive efforts of the three healthy wheels go on as before (one more step of the loops)
    assert effort[5:] == pytest.approx(healthy[5:], rel=0.2)
    assert all(u > 0.0 for u in effort[5:])


def test_the_lost_wheel_is_named_in_the_reason_and_cleared_when_it_is_back(controller):
    feed(controller)
    lose(controller, "br")
    last_effort(controller)
    assert reason(controller).startswith("br: no feedback ")
    feed(controller)
    last_effort(controller)
    assert reason(controller) == ""


def test_the_lost_wheel_runs_again_alone_when_its_feedback_is_back(controller):
    feed(controller)
    lose(controller, "fl")
    assert last_effort(controller)[4] == 0.0
    # only that wheel reports again; the others have been fresh all along
    stamp = controller.get_clock().now().to_msg()
    controller.on_feedback({"fl_steer": 0.0}, {"fl_drive": 0.0}, ["fl_steer", "fl_drive"], stamp)
    for joint in ("fr", "bl", "br"):
        controller.inputs.feedback_time[f"{joint}_drive"] = controller.get_clock().now()
        controller.inputs.feedback_time[f"{joint}_steer"] = controller.get_clock().now()
    effort = last_effort(controller)
    assert controller.state == "running" and effort[4] > 0.0


def test_a_wheel_with_old_feedback_by_age_is_stale_too(controller):
    feed(controller)
    old = controller.get_clock().now() - Duration(seconds=2)
    controller.inputs.feedback_time["bl_drive"] = old
    effort = last_effort(controller)
    assert effort[6] == 0.0 and effort[4] > 0.0 and controller.state == "running"


def test_the_loops_of_a_recovered_wheel_start_from_a_fresh_integrator(controller):
    for _ in range(20):
        feed(controller, speed_setpoint=1.5)
        controller.step()
    wound_up = controller.ctl.pids["fl_drive"].integral
    lose(controller, "fl")
    controller.step()
    assert controller.ctl.pids["fl_drive"].integral == 0.0
    assert controller.ctl.pids["fr_drive"].integral >= wound_up * 0.99
    feed(controller, speed_setpoint=1.5)
    controller.step()
    assert 0.0 < controller.ctl.pids["fl_drive"].integral < wound_up


class Lines:
    """A logger that keeps what is said. `said` holds the lines about a wheel; the lines about a
    change of the controller state, which a start or a loss brings too, are in `everything`."""

    def __init__(self):
        self.everything = []

    @property
    def said(self):
        return [(level, text) for level, text in self.everything if text.startswith("wheel ")]

    def warn(self, text):
        self.everything.append(("warn", text))

    def info(self, text):
        self.everything.append(("info", text))


def test_a_wheel_that_never_reported_is_not_logged_as_lost(controller):
    lines = Lines()
    controller.get_logger = lambda: lines
    controller.step()  # nothing has reported yet: every wheel is stale and none was ever fresh
    assert lines.said == []
    feed(controller)
    controller.step()
    assert lines.said == []  # and none is reported back either


def test_a_wheel_that_reported_and_went_quiet_is_logged_once(controller):
    lines = Lines()
    controller.get_logger = lambda: lines
    feed(controller)
    controller.step()
    controller.inputs.feedback_time["fl_drive"] = controller.get_clock().now() - Duration(seconds=2)
    for _ in range(5):
        controller.step()
    assert [level for level, _ in lines.said] == ["warn"]
    assert "wheel fl" in lines.said[0][1]


def test_the_state_after_a_loss_is_published_once_with_the_new_state_and_wheels(controller):
    feed(controller)
    last_effort(controller)
    controller.state_output.publisher.msgs.clear()
    controller.inputs.feedback_time = {}  # every wheel at once: running becomes feedback_stale
    last_effort(controller)
    sent = controller.state_output.publisher.msgs
    assert len(sent) == 1
    assert sent[0].state == DriveState.FEEDBACK_STALE and sent[0].reason.count("no feedback") == 4


def test_the_diagnostics_warn_with_the_lost_wheel(controller):
    controller.diagnostics.publisher = Sink()
    feed(controller, speed_setpoint=0.5)  # a loop at its limit is a warning too: stay below it
    lose(controller, "fl")
    controller.step()
    controller.publish_diagnostics()
    array = controller.diagnostics.publisher.msgs[-1]
    top = {s.name: s for s in array.status}["mobility/controller"]
    assert top.level == DiagnosticStatus.WARN
    assert top.message.startswith("fl: no feedback for ")
    joints = {s.name: s for s in array.status}
    assert joints["mobility/fl_drive"].level == DiagnosticStatus.WARN
    assert joints["mobility/fr_drive"].level == DiagnosticStatus.OK


def test_with_no_wheel_fresh_the_state_is_feedback_stale(controller):
    feed(controller)
    controller.inputs.feedback_time = {}
    assert last_effort(controller) == [0.0] * 8 and controller.state == "feedback_stale"
    assert reason(controller).count("no feedback") == 4


def test_an_estop_brakes_the_other_wheels_and_leaves_the_lost_one_free(controller):
    feed(controller)
    controller.inputs.velocity.update({j: 2.0 for j in DRIVE_JOINTS})
    lose(controller, "fl")
    controller.on_estop(True)
    effort = last_effort(controller)
    assert controller.state == "braking" and effort[4] == 0.0
    assert all(u < 0.0 for u in effort[5:]), effort


def test_a_remote_controller_cuts_its_one_enable_while_a_wheel_is_lost(ros):
    node = make(ros, remote=True)
    try:
        feed(node)
        assert enabled(node)
        lose(node, "fr")
        assert not enabled(node) and node.state == "running"
        feed(node)
        assert enabled(node)
    finally:
        node.destroy_node()
