"""wheel_controller's control_mode and gain_changes: the switch at start, the dynamic mode's inputs
and reports, and gain changes refused or applied without a jump."""

import math

import pytest
from rclpy.parameter import Parameter
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.settings import PackageFiles
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_msgs.msg import DriveGuard, SlopeEstimate, WheelFeedback, WheelModuleState
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import Imu

pytestmark = pytest.mark.ros


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def build(**params):
    overrides = [Parameter(k.replace("__", "."), value=v) for k, v in params.items()]
    args = PackageFiles().cli_args("wheel_controller")
    return WheelControllerNode(cli_args=args, parameter_overrides=overrides)


@pytest.fixture
def dynamic(ros):
    node = build(control_mode="dynamic")
    for name in ("guard_pub", "slip_pub", "slope_pub"):
        setattr(node.dynamic, name, Sink())
    node.diagnostics.publisher = Sink()
    yield node
    node.destroy_node()


def still():
    pos = {j: 0.0 for j in STEER_JOINTS}
    vel = {j: 0.0 for j in JOINTS}
    sp = {**{j: 0.0 for j in STEER_JOINTS}, **{j: 1.0 for j in DRIVE_JOINTS}}
    return sp, pos, vel


def test_classic_is_the_default_and_builds_nothing_else(ros):
    node = build()
    try:
        assert node.mode == "classic" and node.dynamic is None
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "params", [dict(control_mode="fast"), dict(control_mode="dynamic", remote=True)]
)
def test_a_mode_it_cannot_run_is_refused_at_start(ros, params):
    with pytest.raises(ValueError, match="control_mode"):
        build(**params)


def test_a_bad_dynamic_value_stops_the_dynamic_mode_by_name(ros):
    with pytest.raises(ValueError, match="guard.drive.i_cont"):
        build(control_mode="dynamic", guard__drive__i_cont=-1.0)


def test_dynamic_builds_the_parts_dynamic_yaml_turns_on(dynamic):
    dyn = dynamic.dynamic
    assert set(dyn.guard.j) == set(DRIVE_JOINTS) and dyn.park is not None  # steer_guard is off
    assert set(dyn.loops.observers) == set(STEER_JOINTS) and dyn.loops.drive_observer is None
    assert dyn.terrain is not None and dyn.terrain.term is not None and dyn.terrain.slip is not None


def test_the_observed_loops_run_with_a_smaller_ki(ros, dynamic):
    classic = build()
    try:
        scale = dynamic.dynamic_settings.observer["steer"].ki_scale
        before = classic.ctl.gains("fl_steer").ki
        assert dynamic.ctl.gains("fl_steer").ki == pytest.approx(before * scale)
        assert dynamic.ctl.gains("fl_drive").ki == classic.ctl.gains("fl_drive").ki
    finally:
        classic.destroy_node()


def test_a_dynamic_step_gives_every_joint_a_finite_effort(dynamic):
    sp, pos, vel = still()
    for _ in range(50):
        u = dynamic.dynamic.update(sp, pos, vel, 0.01, {}, ())
    assert set(u) == set(JOINTS) and all(math.isfinite(x) for x in u.values())
    assert all(u[j] > 0.0 for j in DRIVE_JOINTS)  # asked forward


def test_the_reports_carry_the_guard_and_the_slope(dynamic):
    sp, pos, vel = still()
    dynamic.dynamic.update(sp, pos, vel, 0.01, {}, ())
    dynamic.dynamic.report()
    guard = dynamic.dynamic.guard_pub.msgs[-1]
    assert isinstance(guard, DriveGuard) and guard.alarm == DriveGuard.NONE
    assert isinstance(dynamic.dynamic.slope_pub.msgs[-1], SlopeEstimate)
    dynamic.publish_diagnostics()
    joints = {
        s.name: {kv.key for kv in s.values} for s in dynamic.diagnostics.publisher.msgs[-1].status
    }
    assert {"guard_state", "current", "heat", "duty_low", "duty_high"} <= joints[
        "mobility/fl_drive"
    ]


def test_an_imu_sample_in_base_link_starts_the_slope_estimate(dynamic):
    sp, pos, vel = still()
    dynamic.dynamic.update(sp, pos, vel, 0.01, {}, ())
    for k in range(3):
        msg = Imu()
        msg.header.frame_id = "base_link"
        msg.header.stamp.nanosec = 10_000_000 * (k + 1)
        msg.linear_acceleration.z = 9.81
        dynamic.dynamic.on_imu(msg)
    assert dynamic.dynamic.terrain.estimator.ready


def test_measured_currents_reach_the_guard_and_nan_means_no_sensor(dynamic):
    msg = WheelFeedback()
    msg.modules = [
        WheelModuleState(wheel=w, steer_current=math.nan, drive_current=4.0) for w in WHEELS
    ]
    dynamic.dynamic.on_currents(msg)
    assert set(dynamic.dynamic.guard.meas) == set(DRIVE_JOINTS)


def test_without_gain_changes_a_gain_set_is_refused(ros):
    node = build()
    try:
        assert not node.set_parameters([Parameter("steer.kp", value=1.0)])[0].successful
    finally:
        node.destroy_node()


def test_with_gain_changes_a_gain_set_is_applied_to_every_loop_of_its_group(ros):
    node = build(gain_changes=True)
    try:
        assert node.set_parameters([Parameter("drive.kp", value=0.25)])[0].successful
        assert all(node.ctl.gains(j).kp == 0.25 for j in DRIVE_JOINTS)
        assert node.set_parameters([Parameter("fl_drive.kp", value=0.4)])[0].successful
        assert node.ctl.gains("fl_drive").kp == 0.4 and node.ctl.gains("fr_drive").kp == 0.25
    finally:
        node.destroy_node()


@pytest.mark.parametrize("value", [-1.0, math.nan, math.inf, "high"])
def test_with_gain_changes_a_bad_gain_is_refused_and_nothing_changes(ros, value):
    node = build(gain_changes=True)
    try:
        before = node.ctl.gains("fl_drive")
        assert not node.set_parameters([Parameter("drive.kp", value=value)])[0].successful
        assert node.ctl.gains("fl_drive") == before
    finally:
        node.destroy_node()


def test_a_gain_change_while_running_does_not_jump_the_effort(ros):
    node = build(gain_changes=True)
    try:
        sp, pos, vel = still()
        vel = {**vel, **{j: 0.5 for j in DRIVE_JOINTS}}
        for _ in range(30):
            before = node.ctl.update(sp, pos, vel, 0.01)
        node.set_parameters([Parameter("drive.kp", value=0.6)])
        after = node.ctl.update(sp, pos, vel, 0.0001)  # the same inputs, almost no time
        assert after["fl_drive"] == pytest.approx(before["fl_drive"], abs=1e-3)
    finally:
        node.destroy_node()


def test_steer_guard_puts_the_steering_joints_under_the_guard_too(ros):
    node = build(control_mode="dynamic", parts__steer_guard=True)
    try:
        assert set(node.dynamic.guard.j) == set(JOINTS)
        sp, pos, vel = still()
        node.dynamic.update(sp, pos, vel, 0.01, {}, ())
        node.diagnostics.publisher = Sink()
        node.publish_diagnostics()
        status = {
            s.name: {kv.key for kv in s.values} for s in node.diagnostics.publisher.msgs[-1].status
        }
        assert "guard_state" in status["mobility/fl_steer"]
    finally:
        node.destroy_node()


def test_without_steer_guard_the_steering_status_has_no_guard_values(dynamic):
    sp, pos, vel = still()
    dynamic.dynamic.update(sp, pos, vel, 0.01, {}, ())
    dynamic.publish_diagnostics()
    status = {
        s.name: {kv.key for kv in s.values} for s in dynamic.diagnostics.publisher.msgs[-1].status
    }
    assert (
        "guard_state" not in status["mobility/fl_steer"]
        and "guard_state" in status["mobility/fl_drive"]
    )
