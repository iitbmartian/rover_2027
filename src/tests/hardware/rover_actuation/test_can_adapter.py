"""The real rover adapter without the CAN side (dryrun): feedback, commands, faults, exit."""

import math
import signal
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.parameter import Parameter
from rclpy.time import Time
from rover_actuation.can_adapter_node import CanAdapterNode
from rover_actuation.estimators import SteerEstimator
from rover_actuation.protocol import counts_to_rad
from rover_msgs.msg import WheelEncoders, WheelModuleState
from rover_ros_utils.qos import LATCHED
from rover_ros_utils.wheels import WHEELS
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
from std_msgs.msg import Bool, Int8MultiArray

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_actuation"))
SCRIPT = str(
    Path(get_package_prefix("rover_actuation")) / "lib" / "rover_actuation" / "can_adapter"
)


def parameters(**values):
    return [Parameter(name, value=value) for name, value in values.items()]


def adapter(**values):
    return CanAdapterNode(parameter_overrides=parameters(backend="dryrun", **values))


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


def test_commands_follow_the_order_and_the_deadband(ros):
    node = adapter()
    try:
        u = {f"{w}_{k}": 0.0 for w in WHEELS for k in ("steer", "drive")}
        u["fl_drive"], u["br_steer"] = 1.0, -0.5
        drive_dir, drive_pwm, steer_dir, steer_pwm = node.commands(u)
        # order fr, fl, br, bl. 0.9 of 255 is 230, and 0.05 + 0.85 * 0.5 = 0.475 is 121
        assert drive_pwm == [0, 230, 0, 0] and drive_dir == [False, True, False, False]
        assert steer_pwm == [0, 0, 121, 0] and steer_dir == [False] * 4
    finally:
        node.destroy_node()


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_an_effort_that_is_not_finite_gives_no_command(ros, bad):
    node = adapter()
    try:
        u = {f"{w}_{k}": bad for w in WHEELS for k in ("steer", "drive")}
        drive_dir, drive_pwm, steer_dir, steer_pwm = node.commands(u)
        assert drive_pwm == [0] * 4 and steer_pwm == [0] * 4
    finally:
        node.destroy_node()


def test_an_e_stop_sent_before_the_start_is_heard(ros):
    probe = Probe("stop_button")
    probe.create_publisher(Bool, "mobility/estop", LATCHED).publish(Bool(data=True))
    with ros.running(probe):
        node = adapter()
        with ros.running(node):
            wait_for(lambda: node.estop, 10, "the earlier e-stop")
            u = {f"{w}_{k}": 1.0 for w in WHEELS for k in ("steer", "drive")}
            assert node.commands(u)[1] != [0] * 4  # braking: the controller decides
            node.estop_brake = False
            assert node.commands(u)[1] == [0] * 4


@pytest.mark.parametrize(
    "name,value",
    [
        ("update_rate", 0.0),
        ("pwm_max", 0),
        ("pwm_max", 256),  # does not fit the 8 bit pwm field of the wheel boards
        ("max_duty", 1.5),
        ("deadband", 1.0),
        ("deadband", math.nan),
        ("command_order", ["fl", "fl", "br", "bl"]),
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
    ],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    with pytest.raises(ValueError, match=name.split(".")[-1]):
        adapter(**{name: value})


def test_a_bad_value_cannot_be_set_while_running(ros):
    node = adapter()
    try:
        assert not node.set_parameters(parameters(max_duty=0.5))[0].successful
        assert node.set_parameters(parameters(zero_steer="all"))[0].successful
        assert not node.set_parameters(parameters(zero_steer="left"))[0].successful
    finally:
        node.destroy_node()


def test_the_dry_run_matches_its_part_of_the_contract(ros):
    contract = load_contract(SHARE / "contract.yaml", by="all")
    own = {
        side: [e for e in contract[side] if e["topic"].startswith("mobility/")]
        for side in ("subscribes", "publishes")
    }
    watcher, node = Probe("contract_watcher"), adapter()
    with ros.running(watcher, node):
        assert contract_problems(watcher, own, ["can_adapter"], timeout=10) == []


def test_every_key_of_the_settings_file_is_declared(ros):
    node = adapter()
    try:
        params = yaml_parameters(SHARE / "config" / "real_drive.yaml", "can_adapter")
        # joints.<joint>.sign and offset are read as a group by the shared adapter
        mapped = {k for k in params if k.startswith("joints.") and not k.endswith(".deadband")}
        assert mapped and all(k.split(".")[-1] in ("sign", "offset") for k in mapped)
        assert unknown_parameters(node, {k: v for k, v in params.items() if k not in mapped}) == []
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
        # the first drive_command line comes from the node's timer, after run_node installed
        # the handlers, so the signal can never arrive before the program is able to stop on it
        wait_for(lambda: "drive_command" in node.output(), READY_WITHIN, "the node to be ready")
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
