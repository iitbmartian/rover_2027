"""The sending half of the real rover's drive adapter: commands, brake, applied effort, exit."""

import math
import signal
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.parameter import Parameter
from rover_actuators.stm32_blackpill.drive_actuator_node import DriveActuatorNode
from rover_configs import ConfigFiles
from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import BoardHealth, CanHealth
from rover_node_kit.node.parameters import OVERRIDABLE
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    file_overrides,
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


# the files the launch gives the node: the CAN topic names, the board health pair of its one owner,
# then the real target's one file
REAL_DRIVE = ConfigFiles().path("mobility/targets/real_drive.yaml")
FILES = (
    Path(get_package_share_directory("rover_can")) / "config" / "can_topics.yaml",
    ConfigFiles().path("mobility/board_health.yaml"),
    REAL_DRIVE,
)
ARGS = ["--ros-args", *(a for path in FILES for a in ("--params-file", str(path)))]


def settings(**values):
    return file_overrides("drive_actuator", *FILES, **values)


def adapter(**values):
    values = {"require_health": False, **values}
    return DriveActuatorNode(parameter_overrides=settings(backend="dryrun", **values))


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def duties(node, u):
    """The duty of the eight joints of one send, from the four wheel topics."""
    node.applied_pub = Sink()
    node.duty_pubs = {w: Sink() for w in WHEELS}
    node.send(u)
    out = {}
    for wheel, sink in node.duty_pubs.items():
        (msg,) = sink.msgs
        assert list(msg.name) == [f"{wheel}_drive", f"{wheel}_steer"]
        out.update(zip(msg.name, msg.effort, strict=True))
    return out


def test_the_duty_follows_the_deadband(ros):
    node = adapter()
    try:
        u = dict.fromkeys(JOINTS, 0.0)
        u["fl_drive"], u["br_steer"] = 1.0, -0.5
        got = duties(node, u)
        assert got["fl_drive"] == pytest.approx(0.9)
        assert got["br_steer"] == pytest.approx(-0.475)
        assert sum(v != 0.0 for v in got.values()) == 2
    finally:
        node.destroy_node()


def test_each_wheel_is_sent_its_own_two_joints(ros):
    node = adapter()
    try:
        u = dict.fromkeys(JOINTS, 0.0)
        u["br_drive"] = 1.0
        got = duties(node, u)
        assert sorted(got) == sorted(JOINTS) and got["br_drive"] == pytest.approx(0.9)
    finally:
        node.destroy_node()


@pytest.mark.parametrize("bad", [math.nan, math.inf, 1.5])
def test_one_bad_joint_sends_no_duty_to_any_wheel(ros, bad):
    node = adapter()
    try:
        real = node.duty
        node.duty = lambda joint, u: bad if joint == "bl_steer" else real(joint, u)
        node.applied_pub = Sink()
        node.duty_pubs = {w: Sink() for w in WHEELS}
        node.send(dict.fromkeys(JOINTS, 0.5))
        assert all(sink.msgs == [] for sink in node.duty_pubs.values())
        assert node.applied_pub.msgs == []  # nothing went to the motors
    finally:
        node.destroy_node()


def test_a_duty_topic_without_the_wheel_is_refused_by_name(ros):
    with pytest.raises(ValueError, match="duty_topic"):
        adapter(duty_topic="hw/drive/duty")


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_an_effort_that_is_not_finite_gives_no_duty(ros, bad):
    node = adapter()
    try:
        assert set(duties(node, dict.fromkeys(JOINTS, bad)).values()) == {0.0}
    finally:
        node.destroy_node()


def test_a_board_that_is_not_healthy_stops_every_motor(ros):
    node = adapter(require_health=True)
    try:
        u = dict.fromkeys(JOINTS, 0.5)
        assert set(duties(node, u).values()) == {0.0}  # no report yet
        healthy = [BoardHealth(name=w, state=BoardHealth.HEALTHY) for w in WHEELS]
        node.on_health(CanHealth(boards=healthy))
        assert 0.0 not in duties(node, u).values()
        node.on_health(CanHealth(boards=healthy[:3]))
        assert set(duties(node, u).values()) == {0.0}
        assert list(node.applied_pub.msgs[-1].effort) == [0.0] * 8
    finally:
        node.destroy_node()


def test_a_brake_sent_before_the_start_is_heard(ros):
    probe = Probe("stop_button")
    probe.create_publisher(Bool, "safety/brake", LATCHED).publish(Bool(data=True))
    with ros.running(probe):
        node = adapter()
        with ros.running(node):
            wait_for(lambda: node.brake, 10, "the earlier brake")


@pytest.mark.parametrize("brake,expected", [(True, 0.5), (False, 0.0)])
def test_every_send_says_the_applied_effort(ros, brake, expected):
    node = adapter(brake_hold=brake)
    node.applied_pub = Sink()
    try:
        u = dict.fromkeys(JOINTS, 0.5)
        node.on_brake(True)
        node.send(u)
        msg = node.applied_pub.msgs[-1]
        assert list(msg.name) == list(JOINTS) and list(msg.effort) == [expected] * 8
        assert msg.header.stamp.sec > 0
        node.stop_motors()
        assert len(node.applied_pub.msgs) == 5  # the brake's own send, this one, 3 zeros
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
def test_a_brake_that_engages_is_sent_at_once(ros, brake, expected):
    node = paced(brake_hold=brake)
    try:
        node.on_effort(effort(0.5))
        node.now += 0.001  # well inside the spacing
        node.on_brake(True)
        assert sent(node) == [0.5, expected]
        node.on_brake(True)  # heard again, on the second subscription
        node.on_brake(False)  # a release waits for the spacing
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
        node.on_brake(True)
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
        node.on_brake(True)
        node.step()
        assert sent(node) and set(sent(node)) == {0.0}
    finally:
        node.destroy_node()


def test_a_burst_of_efforts_does_not_flood_and_its_last_one_arrives(ros):
    """Real timer and executor."""
    source, sink = Probe("effort_source"), Probe("command_sink")
    pub = source.create_publisher(JointState, "mobility/effort_cmd", 10)
    for w in WHEELS:
        sink.listen(f"hw/drive/{w}/duty", JointState, 1000)
    node = DriveActuatorNode(parameter_overrides=settings(require_health=False))
    with ros.running(source, sink, node):
        up = lambda: all(sink.count(f"hw/drive/{w}/duty") for w in WHEELS)  # noqa: E731
        wait_for(lambda: pub.get_subscription_count() and up(), 10, "up")
        start, before = time.monotonic(), sink.count("hw/drive/fr/duty")
        while time.monotonic() - start < 1.0:
            pub.publish(effort(0.5))
            time.sleep(0.001)
        pub.publish(effort(1.0))
        wait_for(lambda: sink.messages("hw/drive/fr/duty")[-1].effort[0] > 0.89, 5, "the last")
        elapsed = time.monotonic() - start
        count = sink.count("hw/drive/fr/duty") - before
    # 0.008 s apart at most, and no fewer than the repeat alone would give
    assert 50 * elapsed < count <= elapsed / 0.008 + 3


@pytest.mark.parametrize(
    "name,value",
    [
        ("update_rate", 0.0),
        ("duty_depth", 0.0),
        ("send_on_arrival", 1.0),
        ("min_send_interval", 0.0),
        ("min_send_interval", 0.02),  # above the period
        ("repeat_after", 0.005),
        ("repeat_after", 0.5),  # above effort_timeout
        ("effort_timeout", 0.0),
        ("health_timeout", 0.0),
        ("require_health", 1.0),
        ("max_duty", 1.5),
        ("deadband", 1.0),
        ("deadband", math.nan),
        ("joints.fl_drive.invert", True),  # signs are set on the boards
        ("joints.fl_drive.sign", 1.0),  # a setting of the reading half
        ("backend", "can"),
    ],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    values = {"backend": "dryrun", name: value}
    with pytest.raises(ValueError, match=name.split(".")[-1]):
        DriveActuatorNode(parameter_overrides=settings(**values))


def test_the_four_duty_topics_keep_only_the_newest_duty(ros):
    node = DriveActuatorNode(parameter_overrides=settings(require_health=False, backend="elec"))
    try:
        # duty_depth of real_drive.yaml: latest wins. The publisher's own profile, because
        # discovery leaves the queue depth out: the graph shows 0.
        assert sorted(node.duty_pubs) == sorted(WHEELS)
        assert {p.topic_name for p in node.duty_pubs.values()} == {
            f"/hw/drive/{w}/duty" for w in WHEELS
        }
        assert {p.qos_profile.depth for p in node.duty_pubs.values()} == {1}
    finally:
        node.destroy_node()


def test_a_bad_value_cannot_be_set_while_running(ros):
    node = adapter()
    try:
        assert not node.set_parameters(parameters(max_duty=0.5))[0].successful
        assert not node.set_parameters(parameters(health_timeout=1.0))[0].successful
    finally:
        node.destroy_node()


def test_the_dry_run_matches_its_part_of_the_contract(ros):
    contract = load_contract(SHARE / "contract.yaml", by="all")
    own = {
        side: [
            e
            for e in contract[side]
            if e["topic"].startswith(("mobility/", "safety/", "can/")) and e.get("by") == "adapter"
        ]
        for side in ("subscribes", "publishes")
    }
    watcher, node = Probe("contract_watcher"), adapter()
    with ros.running(watcher, node):
        assert contract_problems(watcher, own, ["drive_actuator"], timeout=10) == []


@pytest.mark.parametrize("file", [REAL_DRIVE])
def test_every_key_of_the_settings_files_is_declared(ros, monkeypatch, file):
    # only what the code declares counts, not every key it was given
    monkeypatch.setitem(OVERRIDABLE, "automatically_declare_parameters_from_overrides", False)
    node = adapter()
    try:
        params = yaml_parameters(file, "drive_actuator")
        assert params and unknown_parameters(node, params) == []
    finally:
        node.destroy_node()


# a slow machine needs up to READY_WITHIN to start the program and node.stop waits 15 s for the
# exit, so the limit of each case has room for both
READY_WITHIN = 60


@pytest.mark.limit(READY_WITHIN + 30)
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_program_exits_cleanly(sig):
    # the node is named: a plain -p loses to its block in the settings file
    with NodeProcess([SCRIPT, *ARGS, "-p", "drive_actuator:backend:=dryrun"]) as node:
        # the first duty line comes from the node's timer, after NodeProcess.run installed
        # the handlers, so the signal can never arrive before the program is able to stop on it
        wait_for(lambda: "duty (" in node.output(), READY_WITHIN, "the node to be ready")
        code = node.stop(sig)
    assert_clean_exit(code, node.output())


@pytest.mark.parametrize("rate", [40.0, 200.0])
def test_update_rate_alone_beside_the_settings_file_is_refused_by_name(ros, rate):
    with pytest.raises(ValueError, match="min_send_interval|repeat_after"):
        DriveActuatorNode(parameter_overrides=settings(update_rate=rate, backend="dryrun"))
