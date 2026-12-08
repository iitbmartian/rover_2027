"""The reading half of the real rover's drive adapter, without the CAN side: feedback and faults."""

import math
import signal
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.parameter import Parameter
from rclpy.time import Time
from rover_drive_adapter.joints.joint_names import JOINTS
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_msgs.msg import WheelEncoders, WheelModuleState
from rover_node_kit.values.wheels import WHEELS
from rover_sensors.counts import counts_to_rad
from rover_sensors.drive_sensor_node import DriveSensorNode
from rover_sensors.estimators import SteerEstimator
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Int8MultiArray

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_sensors"))
SCRIPT = str(Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors" / "drive_sensor")


# the counts per turn the numbers below are written for, whatever the real encoders give
COUNTS = {"steer.quad_counts_per_rev": 256.0, "drive.ticks_per_rev": 1024.0}


def parameters(**values):
    return [Parameter(name, value=value) for name, value in values.items()]


def adapter(**values):
    values = {**COUNTS, **values}
    return DriveSensorNode(parameter_overrides=parameters(backend="dryrun", **values))


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def encoder(node, parts="ms", mag=1024, quad=64, imu=0, drive=1000, age=0.0, now=None):
    """One WheelEncoders with the parts m (motor), s (sensor), stamped age s before now (ns)."""
    msg = WheelEncoders(has_motor="m" in parts, has_sensor="s" in parts)
    if msg.has_motor:
        msg.steer_quad, msg.drive_quad = quad, drive
    if msg.has_sensor:
        msg.steer_mag, msg.steer_rate = mag, imu
    stamp = (now or node.get_clock().now().nanoseconds) - int(age * 1e9)
    msg.header.stamp = Time(nanoseconds=stamp).to_msg()
    return msg


def sinks(**values):
    node = adapter(**values)
    node.feedback_pub, node.joint_pub = Sink(), Sink()
    return node


def feed(node, parts="ms", wheels=WHEELS, **values):
    for w in wheels:
        node.on_encoder(w, encoder(node, parts, **values))


def test_counts_become_feedback_and_zeros_at_start_are_ignored(ros):
    node = sinks()
    try:
        feed(node, wheels=["fl"], mag=0, quad=0, imu=0, drive=0)
        node.step()
        assert node.feedback_pub.msgs == []
        feed(node, wheels=["fl"])
        node.step()
        module = node.feedback_pub.msgs[-1].modules[0]
        assert module.wheel == "fl"
        assert module.flags & WheelModuleState.STEER_VALID
        assert module.steer_position == pytest.approx(math.pi / 2, abs=1e-6)
    finally:
        node.destroy_node()


def test_the_parts_arrive_separately_and_the_absolute_angle_starts_the_filter(ros):
    node = sinks()
    try:
        feed(node, "m", ["fl"], quad=5, age=0.03)
        feed(node, "m", ["fl"], quad=5, age=0.02)
        node.step()
        module = node.feedback_pub.msgs[-1].modules[0]
        assert module.flags & WheelModuleState.DRIVE_VALID
        assert not module.flags & WheelModuleState.STEER_VALID
        feed(node, "s", ["fl"], mag=1024, age=0.01)
        feed(node, "m", ["fl"], quad=64)
        node.step()
        module = node.feedback_pub.msgs[-1].modules[0]
        assert module.flags & WheelModuleState.STEER_VALID
        assert module.steer_position == pytest.approx(math.pi / 2, abs=0.01)
    finally:
        node.destroy_node()


@pytest.mark.parametrize("alive", ["m", "s"])
def test_steering_is_dropped_when_one_of_its_parts_stops(ros, alive):
    node = sinks()
    try:
        feed(node, wheels=["fl"], age=0.3)
        feed(node, alive, ["fl"])
        node.step()
        rows = node.feedback_pub.msgs
        flags = rows[-1].modules[0].flags if rows else 0
        assert not flags & WheelModuleState.STEER_VALID
        assert bool(flags & WheelModuleState.DRIVE_VALID) == (alive == "m")
    finally:
        node.destroy_node()


def test_wheel_speed_uses_the_time_of_every_sample_not_its_arrival(ros):
    node = sinks()
    try:
        # 10 samples 10 ms apart, 20 counts each, all delivered at once
        now = node.get_clock().now().nanoseconds
        for i in range(10):
            feed(node, "m", ["fl"], drive=1000 + 20 * i, age=0.01 * (9 - i), now=now)
        node.step()
        module = node.feedback_pub.msgs[-1].modules[0]
        assert module.drive_velocity == pytest.approx(2000 * 2 * math.pi / 1024, rel=1e-3)
        assert module.drive_position == pytest.approx(180 * 2 * math.pi / 1024)
    finally:
        node.destroy_node()


def test_a_stale_wheel_speed_is_not_published_as_fresh(ros):
    node = sinks()
    try:
        now = node.get_clock().now().nanoseconds
        for i in range(3):
            feed(node, "m", ["fl"], drive=1000 + 20 * i, age=0.01 * (2 - i), now=now)
        node.step()
        assert "fl_drive" in node.vel
        node._output("fl", node.get_clock().now().nanoseconds * 1e-9 + 10.0)  # no new data for 10 s
        assert "fl_drive" not in node.vel
    finally:
        node.destroy_node()


def test_every_sample_reaches_the_steering_filter_at_its_own_time(ros):
    node, expected = sinks(), SteerEstimator()
    try:
        counts = [(1024, 0.03), (1088, 0.02), (1152, 0.01)]
        now = node.get_clock().now().nanoseconds
        for mag, age in counts:
            feed(node, "s", ["fl"], mag=mag, imu=3, age=age, now=now)
        for i, (mag, _) in enumerate(counts):
            if i:
                expected.predict(0.01)
            z = (counts_to_rad(mag, node.mag_cpr), None, 3 * node.imu_scale)
            expected.update(z)
        assert node.est["fl"].theta == pytest.approx(expected.theta, abs=1e-3)
    finally:
        node.destroy_node()


@pytest.mark.parametrize("age", [5.0, -5.0])
def test_a_sample_stamped_far_from_the_clock_is_dropped(ros, age):
    node = sinks()
    try:
        feed(node, wheels=["fl"], age=age)
        node.step()
        assert node.feedback_pub.msgs == [] and node.late == 1
    finally:
        node.destroy_node()


def test_a_stamp_that_goes_backwards_does_no_harm(ros):
    node = sinks()
    try:
        for age, drive in ((0.02, 1000), (0.04, 1010), (0.03, 1020), (0.01, 1040)):
            feed(node, wheels=["fl"], drive=drive, age=age)
        node.step()
        module = node.feedback_pub.msgs[-1].modules[0]
        assert module.steer_position == pytest.approx(math.pi / 2, abs=0.01)
        assert math.isfinite(module.drive_velocity)
    finally:
        node.destroy_node()


def test_the_filter_time_never_moves_backwards(ros):
    node = sinks()
    try:
        node._filter("fl", 10.0, (None, None, None))
        node._filter("fl", 9.0, (None, None, None))
        assert node.est_time["fl"] == 10.0
    finally:
        node.destroy_node()


def test_one_feedback_per_complete_set_and_the_timer_takes_over_on_silence(ros):
    node = sinks(feedback_max_wait=0.05, source_timeout=1.0)
    try:
        sent = node.feedback_pub.msgs
        feed(node, "m")
        feed(node, "s", ["fl", "fr", "bl"])
        assert sent == []  # br sensor still missing
        feed(node, "s", ["br"])
        assert len(sent) == 1 and len(sent[0].modules) == 4
        feed(node, "m")
        node.step()  # sets are arriving: the timer adds nothing
        assert len(sent) == 1
        feed(node, "s")
        assert len(sent) == 2
        time.sleep(0.07)
        node.step()
        assert len(sent) == 3
    finally:
        node.destroy_node()


def test_without_publish_on_complete_only_the_timer_publishes(ros):
    node = sinks(feedback_on_complete=False)
    try:
        feed(node)
        assert node.feedback_pub.msgs == []
        node.step()
        assert len(node.feedback_pub.msgs) == 1
    finally:
        node.destroy_node()


def test_the_steering_zero_needs_both_parts(ros):
    node = sinks()
    try:
        feed(node, "m", ["fl"], quad=7)
        node.pending_zero = {"fl"}
        node.step()
        assert node.mag_off["fl"] == 0.0
        feed(node, "s", ["fl"], mag=100)
        node.pending_zero = {"fl"}
        node.step()
        assert (node.mag_off["fl"], node.quad_off["fl"]) == (100.0, 7.0)
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "name,value",
    [
        ("update_rate", 0.0),
        ("source_timeout", 0.0),
        ("applied_effort_timeout", 0.0),
        ("drive.ticks_per_rev", 0.0),
        ("drive.velocity_window", -0.1),
        ("steer.mag_counts_per_rev", 0.0),
        ("steer.t_motor", 0.0),
        ("steer.q_period", 0.0),
        ("feedback_max_wait", 0.0),
        ("max_stamp_offset", math.nan),
        ("sensor_depth", 0),
        ("wheels.fl.mag_offset", math.nan),
        ("joints.fl_drive.sign", math.nan),
        ("backend", "can"),
    ],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    values = {"backend": "dryrun", name: value}
    with pytest.raises(ValueError, match=name.split(".")[-1]):
        DriveSensorNode(parameter_overrides=parameters(**values))


def test_a_bad_value_cannot_be_set_while_running(ros):
    node = adapter()
    try:
        assert not node.set_parameters(parameters(sensor_depth=5))[0].successful
        assert node.set_parameters(parameters(zero_steer="all"))[0].successful
        assert not node.set_parameters(parameters(zero_steer="left"))[0].successful
        assert node.set_parameters(parameters(startup_guard=False))[0].successful
        assert node.startup_guard is False
    finally:
        node.destroy_node()


def sent(node, value):
    effort = [value + 0.01 * i for i in range(len(JOINTS))]
    node.on_applied(JointStateMsg.make(node.get_clock().now().to_msg(), JOINTS, effort=effort))
    return dict(zip(JOINTS, effort, strict=True))


def test_the_feedback_carries_the_effort_last_sent_and_nan_without_it(ros):
    node = sinks(source_timeout=10.0)
    try:
        feed(node)
        module = node.feedback_pub.msgs[-1].modules[0]
        assert math.isnan(module.steer_effort) and math.isnan(module.drive_effort)
        for value in (0.1, -0.5):
            effort = sent(node, value)
            node._publish_state(node.get_clock().now().nanoseconds * 1e-9)
            for m in node.feedback_pub.msgs[-1].modules:
                assert m.steer_effort == pytest.approx(effort[f"{m.wheel}_steer"], abs=1e-7)
                assert m.drive_effort == pytest.approx(effort[f"{m.wheel}_drive"], abs=1e-7)
        node.applied_timeout = 0.02
        time.sleep(0.04)  # the command side went quiet
        node._publish_state(node.get_clock().now().nanoseconds * 1e-9)
        module = node.feedback_pub.msgs[-1].modules[0]
        assert math.isnan(module.steer_effort) and math.isnan(module.drive_effort)
    finally:
        node.destroy_node()


def test_the_dry_run_matches_its_part_of_the_contract(ros):
    contract = load_contract(SHARE / "contract.yaml", by="all")
    own = {
        side: [
            e
            for e in contract[side]
            if e["topic"].startswith("mobility/w") or e["topic"] == "mobility/joint_states"
        ]
        for side in ("subscribes", "publishes")
    }
    watcher, node = Probe("contract_watcher"), adapter()
    with ros.running(watcher, node):
        assert contract_problems(watcher, own, ["drive_sensor"], timeout=10) == []
        # the dry run reads nothing, not even the effort of the command side
        assert node.count_subscribers("encoder_data_FL") == 0
        assert node.count_subscribers("mobility/applied_effort") == 0


@pytest.mark.parametrize("file", ["real_drive.yaml", "directions.yaml"])
def test_every_key_of_the_settings_files_is_declared(ros, file):
    node = adapter()
    try:
        params = yaml_parameters(SHARE / "config" / file, "drive_sensor")
        # joints.<joint>.offset is read as a group by the shared feedback node
        mapped = {k for k in params if k.startswith("joints.")}
        assert all(k.split(".")[-1] == "offset" for k in mapped)
        rest = {k: v for k, v in params.items() if k not in mapped}
        assert rest and unknown_parameters(node, rest) == []
    finally:
        node.destroy_node()


# a slow machine needs up to READY_WITHIN to start the program and node.stop waits 15 s for the
# exit, so the limit of each case has room for both
READY_WITHIN = 60


@pytest.mark.limit(READY_WITHIN + 30)
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_program_exits_cleanly(sig):
    command = [SCRIPT, "--ros-args", "-p", "backend:=dryrun"]
    with NodeProcess(command) as node:
        wait_for(lambda: "dryrun" in node.output(), READY_WITHIN, "the node to be ready")
        # the line comes from the constructor: give NodeProcess.run time to install the handlers
        time.sleep(1.0)
        code = node.stop(sig)
    assert_clean_exit(code, node.output())


@pytest.mark.parametrize("raw", [2**31 - 1, -(2**31), 200_000])  # above 200 rad/s
def test_an_out_of_range_steering_rate_does_not_reach_the_feedback(ros, raw):
    node = sinks()
    try:
        for i in range(10):
            feed(node, mag=1024, quad=64, imu=raw, drive=1000 + i)
        for msg in node.feedback_pub.msgs:
            for m in msg.modules:
                assert math.isnan(m.steer_velocity) or abs(m.steer_velocity) < 1.0
        assert node.feedback_pub.msgs
    finally:
        node.destroy_node()


def test_a_counter_jump_too_fast_for_any_wheel_gives_no_speed(ros):
    node = sinks()
    try:
        now = node.get_clock().now().nanoseconds
        for age, count in ((0.002, 1000), (0.001, 30000)):
            node.on_encoder("fl", encoder(node, "m", drive=count, age=age, now=now))
        node._publish_state(now * 1e-9)
        assert "fl_drive" not in node.vel
    finally:
        node.destroy_node()


@pytest.mark.parametrize("switches,hit", [([0, 0], 0), ([1, 0], 1), ([0, 1], 1)])
def test_either_limit_switch_of_a_wheel_counts(ros, switches, hit):
    node = adapter()
    try:
        node.on_limit("fl", Int8MultiArray(data=switches))
        assert node.limit["fl"] == hit
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "name", ["wheels.fl.steer_magent.invert", "wheels.fx.steer_gyro.invert", "wheels.fl.mag_ofset"]
)
def test_a_wheel_setting_that_does_not_exist_is_refused(ros, name):
    with pytest.raises(ValueError, match=name):
        adapter(**{name: True})


def test_a_flapping_sensor_health_warns_at_most_once_a_second_per_wheel(ros, monkeypatch):
    node = adapter()
    lines = []

    class Log:
        def warn(self, text, **_):
            lines.append(text)

        def __getattr__(self, _):
            return lambda *_a, **_k: None

    monkeypatch.setattr(node, "get_logger", lambda: Log(), raising=False)
    for step in range(400):  # a noisy sensor line: the flag changes with every message
        node.on_health("fl", Int8MultiArray(data=[step % 2, 0]))
        node.on_health("fr", Int8MultiArray(data=[step % 2, 0]))
    assert len(lines) == 2  # one for each wheel
    assert node.health["fl"] == [1, 0]  # the state still follows every message
    node.destroy_node()
