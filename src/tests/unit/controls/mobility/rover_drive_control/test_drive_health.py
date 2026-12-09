"""Whether data comes from every wheel and goes to every wheel, judged from arrival times."""

import math

import pytest
from rover_drive_control.health.rules.drive_health import DriveHealth
from rover_drive_control.health.rules.health_limits import HealthLimits
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS

pytestmark = pytest.mark.unit

LIMITS = HealthLimits(
    feedback_timeout=0.3,
    command_timeout=0.3,
    setpoint_timeout=0.3,
    cmd_vel_timeout=0.5,
    rate_window=2.0,
)
STEP = 0.02  # s, 50 Hz


class Rig:
    """A drive health fed at 50 Hz with the joints and streams a test lets through."""

    def __init__(self):
        self.health = DriveHealth(LIMITS)
        self.now = 0.0

    def run(self, seconds, feedback=JOINTS, commands=JOINTS, setpoints=True, cmd_vel=None):
        """Let `seconds` pass. cmd_vel: None sends none, False a zero command, True a moving one."""
        for _ in range(round(seconds / STEP)):
            self.now += STEP
            if feedback:
                self.health.take_feedback(feedback, self.now)
            if commands:
                self.health.take_commands(commands, self.now)
            if setpoints:
                self.health.take_setpoints(self.now)
            if cmd_vel is not None:
                self.health.take_cmd_vel(cmd_vel, self.now)
        return self.report()

    def report(self):
        return self.health.report(self.now)


def without(wheel, joints=JOINTS, kind=""):
    """The joints but those of a wheel, or only its `kind` (steer or drive) joint."""
    return tuple(j for j in joints if not (j.startswith(wheel) and kind in j))


def test_every_wheel_that_sends_and_receives_is_ok_with_its_rates():
    report = Rig().run(3.0, cmd_vel=True)
    assert (report.state, report.level) == ("ok", "ok")
    assert report.reason == "all wheels send data and receive commands"
    for wheel in report.wheels.values():
        assert (wheel.feedback.state, wheel.command.state) == ("ok", "ok")
        assert wheel.feedback.rate == pytest.approx(50.0, abs=1.0)
        assert wheel.command.rate == pytest.approx(50.0, abs=1.0)
        assert wheel.feedback.age < 0.05
    assert report.setpoint_rate == pytest.approx(50.0, abs=1.0)


def test_a_wheel_that_never_sent_is_never_seen_not_stale():
    report = Rig().run(2.0, feedback=without("fl"), cmd_vel=True)
    assert report.wheels["fl"].feedback.state == "never_seen"
    assert report.wheels["fl"].feedback.age == math.inf
    assert report.wheels["fr"].feedback.state == "ok"
    assert report.state == "wheel_silent"
    assert report.level == "error"
    assert "no data coming from wheel fl" in report.reason


def test_a_wheel_that_stops_sending_turns_stale_after_the_timeout():
    rig = Rig()
    rig.run(1.0, cmd_vel=True)
    soon = rig.run(0.2, feedback=without("br"), cmd_vel=True)
    assert soon.wheels["br"].feedback.state == "ok"  # still inside the 0.3 s timeout
    late = rig.run(0.4, feedback=without("br"), cmd_vel=True)
    assert late.wheels["br"].feedback.state == "stale"
    assert 0.0 < late.wheels["br"].feedback.rate < 40.0  # falling as the gap grows
    assert (late.state, late.reason) == ("wheel_silent", "no data coming from wheel br")


def test_a_wheel_with_only_one_joint_arriving_is_missing_that_joint():
    report = Rig().run(2.0, feedback=without("bl", kind="drive"), cmd_vel=True)
    feedback = report.wheels["bl"].feedback
    assert (feedback.state, feedback.absent) == ("missing", ("drive",))
    assert report.reason == "no data coming from wheel bl (drive)"


def test_a_wheel_with_one_joint_gone_after_both_arrived_is_missing_too():
    rig = Rig()
    rig.run(1.0)
    report = rig.run(0.6, feedback=without("fr", kind="steer"))
    assert report.wheels["fr"].feedback.state == "missing"
    assert report.wheels["fr"].feedback.absent == ("steer",)


def test_several_silent_wheels_are_named_in_the_wheel_order():
    report = Rig().run(2.0, feedback=without("br", without("fl")), cmd_vel=True)
    assert report.reason == "no data coming from wheels fl, br"


def test_commands_without_any_feedback_are_commands_not_reaching_the_wheels():
    report = Rig().run(2.0, feedback=(), cmd_vel=True)
    assert report.state == "commands_lost"
    assert report.level == "error"
    assert report.reason == (
        "commands not reaching wheels fl, fr, bl, br: setpoints and effort flow "
        "but no feedback comes back"
    )


def test_no_feedback_and_no_commands_is_no_data_from_any_wheel_with_the_cause_upstream():
    report = Rig().run(2.0, feedback=(), commands=(), setpoints=False, cmd_vel=True)
    assert report.state == "no_feedback"
    assert report.reason.startswith("no data coming from any wheel; ")
    assert "setpoints silent" in report.reason


def test_the_drive_is_ok_again_once_the_feedback_returns():
    rig = Rig()
    rig.run(1.0, cmd_vel=True)
    broken = rig.run(1.0, feedback=without("fl"), cmd_vel=True)
    assert broken.state == "wheel_silent"
    back = rig.run(0.2, cmd_vel=True)
    assert (back.state, back.level) == ("ok", "ok")
    assert back.wheels["fl"].feedback.state == "ok"


def test_silent_setpoints_are_reported_as_such_while_the_wheels_answer():
    rig = Rig()
    rig.run(1.0, cmd_vel=True)
    report = rig.run(1.0, setpoints=False, cmd_vel=True)
    assert report.state == "no_setpoints"
    assert report.level == "error"
    assert "no wheel setpoints arrive" in report.reason


def test_silent_effort_is_reported_for_every_wheel_when_the_controller_is_quiet():
    rig = Rig()
    rig.run(1.0, cmd_vel=True)
    report = rig.run(1.0, commands=(), cmd_vel=True)
    assert report.state == "no_commands"
    assert report.reason == "effort silent: no effort commands arrive for any wheel"


def test_an_effort_message_that_leaves_a_wheel_out_names_that_wheel():
    report = Rig().run(2.0, commands=without("fr"), cmd_vel=True)
    assert report.state == "no_commands"
    assert report.reason == "no commands for wheel fr: the effort command leaves it out"
    assert report.wheels["fr"].command.state == "never_seen"
    assert report.wheels["fl"].command.state == "ok"


def test_a_cmd_vel_that_goes_silent_while_asking_for_motion_is_a_warning():
    rig = Rig()
    rig.run(1.0, cmd_vel=True)
    report = rig.run(1.0)
    assert (report.state, report.level) == ("cmd_vel_silent", "warn")
    assert "cmd_vel silent" in report.reason
    assert report.cmd_vel_age > 0.9


def test_a_cmd_vel_that_goes_silent_after_a_zero_is_only_idle():
    rig = Rig()
    rig.run(1.0, cmd_vel=False)
    report = rig.run(1.0)
    assert (report.state, report.level) == ("idle", "ok")
    assert report.reason == "cmd_vel silent: nothing asks the wheels to move"


def test_a_cmd_vel_never_heard_is_idle_and_says_so():
    report = Rig().run(2.0)
    assert (report.state, report.level) == ("idle", "ok")
    assert report.reason == "cmd_vel never heard: nothing has asked the wheels to move yet"
    assert report.cmd_vel_age == math.inf


def test_the_estop_is_a_warning_and_explains_the_silent_cmd_vel():
    rig = Rig()
    rig.run(1.0, cmd_vel=True)
    rig.health.set_estop(True)
    report = rig.run(1.0)
    assert (report.state, report.level) == ("estop", "warn")
    assert report.estop is True


def test_a_broken_wheel_is_not_hidden_by_the_estop():
    rig = Rig()
    rig.health.set_estop(True)
    report = rig.run(2.0, feedback=without("fl"))
    assert report.state == "wheel_silent"
    assert "e-stop engaged" in report.reason


def test_the_estop_is_unknown_until_it_is_heard():
    assert Rig().run(0.1).estop is None


def test_the_drive_state_of_the_controller_is_passed_through():
    rig = Rig()
    rig.health.set_drive_state("feedback_stale", "a wheel has no fresh feedback")
    report = rig.run(0.1, cmd_vel=True)
    assert (report.drive_state, report.drive_reason) == (
        "feedback_stale",
        "a wheel has no fresh feedback",
    )


def test_a_joint_name_of_no_wheel_is_ignored_and_a_lone_drive_joint_is_missing_its_steer():
    rig = Rig()
    rig.health.take_commands(("arm_joint", *DRIVE_JOINTS), 1.0)
    command = rig.health.report(1.0).wheels["fl"].command
    assert (command.state, command.absent) == ("missing", ("steer",))


def test_with_the_loops_remote_no_effort_is_expected_and_the_drive_stays_ok():
    rig = Rig()
    rig.health = DriveHealth(LIMITS, remote=True)
    report = rig.run(3.0, commands=(), cmd_vel=True)
    assert (report.state, report.level) == ("ok", "ok")
    assert all(w.command.state == "remote" for w in report.wheels.values())


def test_with_the_loops_remote_missing_feedback_is_still_named():
    rig = Rig()
    rig.health = DriveHealth(LIMITS, remote=True)
    report = rig.run(1.0, feedback=without("fl"), commands=(), cmd_vel=True)
    assert report.state == "wheel_silent"
    assert "fl" in report.reason


def test_with_the_loops_remote_lost_commands_are_judged_by_the_setpoints_alone():
    rig = Rig()
    rig.health = DriveHealth(LIMITS, remote=True)
    report = rig.run(1.0, feedback=(), commands=(), cmd_vel=True)
    assert report.state == "commands_lost"
