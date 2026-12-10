"""The guard values of wheel_controller in the wheel rows of mobility/health (dynamic mode)."""

import pytest
from rover_drive_control.health.guard_values import GuardValues
from rover_drive_control.health.health_rows import HealthRows
from rover_drive_control.health.rules.drive_health import DriveHealth
from rover_drive_control.health.rules.health_limits import HealthLimits
from rover_drive_joints.joint_names import JOINTS

pytestmark = pytest.mark.unit

OK = {"guard_state": "ok", "current": "1.00", "current_source": "model", "heat": "0.010"}
OK.update(duty_low="-1.000", duty_high="1.000", traction_limited="False", sensor_mismatch="False")


def report():
    health = DriveHealth(HealthLimits(0.3, 0.3, 0.3, 0.5, 2.0))
    for i in range(51):
        now = i * 0.02
        health.take_feedback(JOINTS, now)
        health.take_commands(JOINTS, now)
        health.take_setpoints(now)
        health.take_cmd_vel(True, now)
    return health.report(1.0)


def test_only_the_controller_s_joint_statuses_with_guard_values_are_kept():
    guard = GuardValues(max_age=2.0)
    guard.take([("mobility/fl_drive", OK), ("mobility/controller", {"estop": "False"})], 0.0)
    guard.take([("mobility/fr_drive", {"setpoint": "1.0"})], 0.0)  # classic: no guard values
    assert set(guard.joints) == {"fl_drive"}
    assert guard.of("fl", 1.0)["drive_heat"] == "0.010" and guard.of("fr", 1.0) == {}


def test_old_values_are_left_out():
    guard = GuardValues(max_age=2.0)
    guard.take([("mobility/fl_drive", OK)], 0.0)
    assert guard.of("fl", 2.5) == {}


def test_a_wheel_row_carries_its_guard_values_and_warns_while_one_is_not_ok():
    hot = dict(OK, guard_state="overload", sensor_mismatch="True")
    guard = {"fl": {f"drive_{k}": v for k, v in hot.items()}}
    guard["fr"] = {f"drive_{k}": v for k, v in OK.items()}
    rows = {r.name: r for r in HealthRows.of(report(), guard)}
    fl, fr = rows["mobility/health/fl"], rows["mobility/health/fr"]
    assert fl.level == "warn" and fl.message == "drive guard overload; drive sensor mismatch"
    assert fl.values["drive_guard_state"] == "overload"
    assert fr.level == "ok" and fr.values["drive_current"] == "1.00"


def test_without_guard_values_the_rows_are_as_in_classic():
    assert HealthRows.of(report()) == HealthRows.of(report(), {})
