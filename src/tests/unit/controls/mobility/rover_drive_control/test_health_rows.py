"""The health report as the rows of a diagnostic array: one for the drive, one for each wheel."""

import pytest
from rover_drive_control.health.health_rows import HealthRows
from rover_drive_control.health.rules.drive_health import DriveHealth
from rover_drive_control.health.rules.health_limits import HealthLimits
from rover_drive_joints.joint_names import JOINTS

pytestmark = pytest.mark.unit

LIMITS = HealthLimits(0.3, 0.3, 0.3, 0.5, 2.0)


def report_after(seconds, feedback=JOINTS):
    health = DriveHealth(LIMITS)
    for i in range(round(seconds * 50) + 1):
        now = i * 0.02
        health.take_feedback(feedback, now)
        health.take_commands(JOINTS, now)
        health.take_setpoints(now)
        health.take_cmd_vel(True, now)
    return health.report(seconds)


def test_there_is_one_row_for_the_drive_then_one_for_each_wheel_in_order():
    rows = HealthRows.of(report_after(2.0))
    assert [r.name for r in rows] == [
        "mobility/health",
        "mobility/health/fl",
        "mobility/health/fr",
        "mobility/health/bl",
        "mobility/health/br",
    ]


def test_the_drive_row_carries_the_state_the_reason_and_the_stream_ages():
    drive = HealthRows.of(report_after(2.0))[0]
    assert (drive.level, drive.message) == ("ok", "all wheels send data and receive commands")
    assert drive.values["state"] == "ok"
    assert drive.values["estop"] == "unknown"
    assert drive.values["setpoint_rate"] == "50.0"
    assert drive.values["cmd_vel_age"] == "0.00"
    assert drive.values["drive_state"] == "unknown"


def test_a_wheel_row_has_the_ages_the_rates_and_both_states():
    fl = HealthRows.of(report_after(2.0))[1]
    assert (fl.level, fl.message) == ("ok", "ok")
    assert fl.values == {
        "feedback_state": "ok",
        "feedback_age": "0.00",
        "feedback_rate": "50.0",
        "feedback_absent": "",
        "command_state": "ok",
        "command_age": "0.00",
        "command_rate": "50.0",
        "command_absent": "",
    }


def test_a_silent_wheel_is_an_error_row_that_says_what_is_wrong():
    rows = HealthRows.of(report_after(2.0, feedback=[j for j in JOINTS if not j.startswith("fr")]))
    fr = next(r for r in rows if r.name.endswith("/fr"))
    assert (fr.level, fr.message) == ("error", "feedback never seen")
    assert fr.values["feedback_age"] == "never"
    assert rows[0].level == "error"


def test_a_missing_joint_is_named_in_the_message():
    rows = HealthRows.of(report_after(2.0, feedback=[j for j in JOINTS if j != "bl_drive"]))
    bl = next(r for r in rows if r.name.endswith("/bl"))
    assert bl.message == "feedback missing drive"
    assert bl.values["feedback_absent"] == "drive"


def test_a_wheel_with_remote_loops_has_no_command_fault():
    health = DriveHealth(LIMITS, remote=True)
    for i in range(101):
        now = i * 0.02
        health.take_feedback(JOINTS, now)
        health.take_setpoints(now)
    rows = HealthRows.of(health.report(2.0))
    assert [r.level for r in rows[1:]] == ["ok"] * 4
    assert rows[1].values["command_state"] == "remote"
