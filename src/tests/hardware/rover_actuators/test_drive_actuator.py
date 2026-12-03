"""The sending half of the real rover's drive adapter: commands, e-stop, applied effort, exit."""

import math
import signal
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.parameter import Parameter
from rover_actuators.drive_actuator_node import DriveActuatorNode
from rover_msgs.msg import DriveCommand
from rover_ros_utils.qos import LATCHED
from rover_ros_utils.topics import JOINTS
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
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_actuators"))
SCRIPT = str(
    Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators" / "drive_actuator"
)


def parameters(**values):
    return [Parameter(name, value=value) for name, value in values.items()]


def adapter(**values):
    return DriveActuatorNode(parameter_overrides=parameters(backend="dryrun", **values))


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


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


def test_a_motor_wired_the_other_way_round_is_turned_by_invert(ros):
    node = adapter(**{"joints.fl_drive.invert": True})
    try:
        u = dict.fromkeys(JOINTS, 0.5)
        drive_dir, drive_pwm, _, _ = node.commands(u)
        assert drive_dir == [True, False, True, True] and drive_pwm == [121] * 4
    finally:
        node.destroy_node()


@pytest.mark.parametrize("brake,expected", [(True, 0.5), (False, 0.0)])
def test_every_send_says_the_applied_effort(ros, brake, expected):
    node = adapter(estop_brake=brake)
    node.applied_pub = Sink()
    try:
        u = dict.fromkeys(JOINTS, 0.5)
        node.on_estop(True)
        node.send(u)
        msg = node.applied_pub.msgs[-1]
        assert list(msg.name) == list(JOINTS) and list(msg.effort) == [expected] * 8
        assert msg.header.stamp.sec > 0
        node.stop_motors()
        assert len(node.applied_pub.msgs) == 5  # the e-stop's own send, this one, 3 zeros
        assert list(node.applied_pub.msgs[-1].effort) == [0.0] * 8
    finally:
        node.destroy_node()


class FakeTimer:
    def __init__(self):
        self.timer_period_ns, self.resets = 0, 0

    def reset(self):
        self.resets += 1


def paced(**values):
    """An adapter on a fake clock: node.now is in seconds, its sends are in node.applied_pub."""
    node = adapter(**values)
    node.applied_pub, node.timer, node.now = Sink(), FakeTimer(), 100.0
    node._seconds = lambda: node.now
    return node


def effort(value):
    return JointState(name=list(JOINTS), effort=[value] * len(JOINTS))


def sent(node):
    return [m.effort[0] for m in node.applied_pub.msgs]


def test_a_new_effort_is_sent_at_once_and_inside_the_spacing_at_its_end(ros):
    node = paced()
    try:
        node.on_effort(effort(0.2))
        assert sent(node) == [0.2] and node.timer.timer_period_ns == pytest.approx(20e6, abs=10)
        node.now += 0.003
        node.on_effort(effort(0.3))
        node.on_effort(effort(0.4))
        assert sent(node) == [0.2]
        assert node.timer.timer_period_ns == pytest.approx(5e6, abs=10) and node.timer.resets == 2
        node.step()  # a stale firing, before its time
        assert sent(node) == [0.2]
        node.now += 0.005001
        node.step()
        assert sent(node) == [0.2, 0.4]
        node.now += 0.0201
        node.step()  # the repeat
        assert sent(node) == [0.2, 0.4, 0.4] and node.timer.timer_period_ns <= 10e6
    finally:
        node.destroy_node()


@pytest.mark.parametrize("brake,expected", [(True, 0.5), (False, 0.0)])
def test_an_e_stop_that_engages_is_sent_at_once(ros, brake, expected):
    node = paced(estop_brake=brake)
    try:
        node.on_effort(effort(0.5))
        node.now += 0.001  # well inside the spacing
        node.on_estop(True)
        assert sent(node) == [0.5, expected]
        node.on_estop(True)  # heard again, on the second subscription
        node.on_estop(False)  # a release waits for the spacing
        assert sent(node) == [0.5, expected]
        node.now += 0.0081
        node.step()
        assert sent(node) == [0.5, expected, 0.5]
    finally:
        node.destroy_node()


def test_without_send_on_arrival_only_the_timer_sends(ros):
    node = paced(send_on_arrival=False)
    try:
        node.on_effort(effort(0.5))
        node.on_estop(True)
        assert sent(node) == []
        node.step()
        node.step()
        assert sent(node) == [0.5, 0.5] and node.timer.resets == 0
    finally:
        node.destroy_node()


@pytest.mark.parametrize("on_arrival", [True, False])
def test_after_the_zeros_of_the_exit_nothing_else_is_sent(ros, on_arrival):
    node = paced(send_on_arrival=on_arrival)
    try:
        node.on_effort(effort(0.5))
        node.stop_motors()
        node.applied_pub.msgs.clear()
        # what the spin after the zeros may still run
        node.now += 1.0
        node.on_effort(effort(0.7))
        node.on_estop(True)
        node.step()
        assert sent(node) and set(sent(node)) == {0.0}
    finally:
        node.destroy_node()


def test_a_burst_of_efforts_does_not_flood_and_its_last_one_arrives(ros):
    """Real timer and executor."""
    source, sink = Probe("effort_source"), Probe("command_sink")
    pub = source.create_publisher(JointState, "mobility/effort_cmd", 10)
    sink.listen("drive_command", DriveCommand, 1000)
    node = DriveActuatorNode()
    with ros.running(source, sink, node):
        wait_for(lambda: pub.get_subscription_count() and sink.count("drive_command"), 10, "up")
        start, before = time.monotonic(), sink.count("drive_command")
        while time.monotonic() - start < 1.0:
            pub.publish(effort(0.5))
            time.sleep(0.001)
        pub.publish(effort(1.0))
        wait_for(lambda: sink.messages("drive_command")[-1].drive_pwm[0] == 230, 5, "the last")
        elapsed = time.monotonic() - start
        count = sink.count("drive_command") - before
    # 0.008 s apart at most, and no fewer than the repeat alone would give
    assert 50 * elapsed < count <= elapsed / 0.008 + 3


@pytest.mark.parametrize(
    "name,value",
    [
        ("update_rate", 0.0),
        ("send_on_arrival", 1.0),
        ("min_send_interval", 0.0),
        ("min_send_interval", 0.02),  # above the period
        ("repeat_after", 0.005),
        ("repeat_after", 0.5),  # above effort_timeout
        ("effort_timeout", 0.0),
        ("pwm_max", 0),
        ("pwm_max", 256),  # does not fit the 8 bit pwm field of the wheel boards
        ("max_duty", 1.5),
        ("deadband", 1.0),
        ("deadband", math.nan),
        ("command_order", ["fl", "fl", "br", "bl"]),
        ("joints.fl_drive.invert", 1.0),
        ("joints.fl_drive.sign", 1.0),  # a setting of the reading half
        ("backend", "can"),
    ],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    values = {"backend": "dryrun", name: value}
    with pytest.raises(ValueError, match=name.split(".")[-1]):
        DriveActuatorNode(parameter_overrides=parameters(**values))


def test_a_bad_value_cannot_be_set_while_running(ros):
    node = adapter()
    try:
        assert not node.set_parameters(parameters(max_duty=0.5))[0].successful
        assert not node.set_parameters(parameters(pwm_max=100))[0].successful
    finally:
        node.destroy_node()


def test_the_dry_run_matches_its_part_of_the_contract(ros):
    contract = load_contract(SHARE / "contract.yaml", by="all")
    own = {
        side: [
            e
            for e in contract[side]
            if e["topic"].startswith("mobility/") and e.get("by") == "adapter"
        ]
        for side in ("subscribes", "publishes")
    }
    watcher, node = Probe("contract_watcher"), adapter()
    with ros.running(watcher, node):
        assert contract_problems(watcher, own, ["drive_actuator"], timeout=10) == []


@pytest.mark.parametrize("file", ["real_drive.yaml", "directions.yaml"])
def test_every_key_of_the_settings_files_is_declared(ros, file):
    node = adapter()
    try:
        params = yaml_parameters(SHARE / "config" / file, "drive_actuator")
        assert params and unknown_parameters(node, params) == []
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


@pytest.mark.parametrize("rate", [40.0, 100.0, 200.0])
def test_the_send_spacing_of_the_settings_file_follows_update_rate(ros, rate):
    path = Path(get_package_share_directory("rover_actuators")) / "config" / "real_drive.yaml"
    values = {**yaml_parameters(path, "drive_actuator"), "update_rate": rate, "backend": "dryrun"}
    node = DriveActuatorNode(parameter_overrides=[Parameter(n, value=v) for n, v in values.items()])
    try:
        assert node.get_parameter("min_send_interval").value == pytest.approx(0.8 / rate)
        assert node.get_parameter("repeat_after").value == pytest.approx(2.0 / rate)
    finally:
        node.destroy_node()
