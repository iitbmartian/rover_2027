"""The can_bus node as a real process, with fake boards on vcan0. Tests that need the bus are
skipped where vcan0 does not exist."""

import signal
import threading
import time
from contextlib import contextmanager
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix
from can_boards import (
    CHANNEL,
    NO_CHANNEL,
    NOT_AT_START,
    SAFE_AT_START,
    WHEEL_SAFE,
    Boards,
    can_id,
    require_bus,
    says_disconnected,
)
from configs_values import DRIVER, DRIVER_FILE, full, node_args
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.srv import GetParameters
from rover_configs.plain_yaml import PlainYaml
from rover_msgs.msg import CanFrame
from rover_msgs.srv import CanBoards
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, settle, wait_for

pytestmark = pytest.mark.ros

DEVICES = {
    "fr": 1,
    "fl": 2,
    "br": 3,
    "bl": 4,
    "wrist": 9,
    "shoulder": 6,
    "elbow": 7,
    "base": 8,
    "gripper": 10,
}
MOTORS = 9  # type of the wheel class's motors frame: drive, steer and sequence, 5 bytes
COMMAND = bytes([1, 100, 0, 0, 1])  # a motors command that is not the safe frame
SAFE = bytes(5)  # the safe frame of motors
EVENT_DEPTH = 4  # tx_depth of the ODrives in configs/can/nodes.yaml, the boards sent events
DRIVE_FR = can_id(1, MOTORS)
HEARTBEAT_FR = can_id(1, 2)


def node_argv(channel, **params):
    executable = Path(get_package_prefix("rover_can_bus")) / "lib" / "rover_can_bus" / "can_bus"
    config = full(DRIVER_FILE)
    argv = [str(executable), "--ros-args", *node_args(DRIVER), "--params-file", str(config)]
    for name, value in {"channel": channel, **params}.items():
        argv += ["-p", f"{name}:={value}"]
    return argv


def frame(node, kind, data=(), length=None):
    padded = [*data, *[0] * (8 - len(data))]
    return CanFrame(
        node_id=node, type=kind, length=len(data) if length is None else length, data=padded
    )


class TxTopics:
    """One publisher per board, on can/<board>/tx. publish() picks the board from the node_id."""

    def __init__(self, probe):
        self.by_name = {n: probe.create_publisher(CanFrame, f"can/{n}/tx", 200) for n in DEVICES}
        self.by_node = {node: self.by_name[n] for n, node in DEVICES.items()}

    def publish(self, msg, board=None):
        pub = self.by_name[board] if board else self.by_node.get(msg.node_id, self.by_name["fr"])
        pub.publish(msg)

    def all_heard(self):
        return all(p.get_subscription_count() > 0 for p in self.by_name.values())


def state_of(probe, client):
    if not client.service_is_ready():
        return None
    future = client.call_async(GetState.Request())
    wait_for(future.done, 5.0, "the lifecycle state")
    return future.result().current_state.id


@contextmanager
def running_node(ros, probe, channel=CHANNEL, **params):
    """The node, active and connected to the probe."""
    tx = TxTopics(probe)
    client = probe.create_client(GetState, "can_bus_can0/get_state")
    with ros.running(probe), NodeProcess(node_argv(channel, **params)) as node:

        def active():
            assert node.alive(), f"the node exited\n{node.output()}"
            return state_of(probe, client) == State.PRIMARY_STATE_ACTIVE

        wait_for(active, 15.0, "can_bus to become active")
        wait_for(tx.all_heard, 10.0, "can_bus to hear every can/<board>/tx")
        yield node, tx


@pytest.fixture
def boards():
    require_bus()
    fake = Boards()
    yield fake
    fake.close()


def listen_rx(probe):
    for name in DEVICES:
        probe.listen(f"can/{name}/rx", CanFrame, 5000)


def wait_until_heard(probe, boards):
    """Send from every board until each topic has delivered, then forget those messages."""

    def all_heard():
        for node in DEVICES.values():
            boards.send(can_id(node, 1))
        time.sleep(0.05)
        return all(probe.count(f"can/{name}/rx") for name in DEVICES)

    wait_for(all_heard, 10.0, "a frame on every can/rx topic")
    settle(0.2)  # let the warm up frames arrive before they are forgotten
    probe.rx.clear()


@pytest.mark.limit(40)
def test_frames_reach_the_topic_of_their_board(ros, boards):
    probe = Probe()
    listen_rx(probe)
    with running_node(ros, probe):
        wait_until_heard(probe, boards)
        sent = {
            "fr": (9, bytes([1, 2, 3])),
            "bl": (31, bytes(range(8))),
            "shoulder": (1, b""),
            "base": (0, bytes([255])),
        }
        boards.send(can_id(20, 1), b"\x07")  # no such board
        before = time.time_ns()
        for name, (kind, data) in sent.items():
            boards.send(can_id(DEVICES[name], kind), data)
        for name in sent:
            probe.wait_for_messages(f"can/{name}/rx")
        settle(0.2)
        after = time.time_ns()
        for name in DEVICES:
            got = probe.messages(f"can/{name}/rx")
            if name not in sent:
                assert got == [], name
                continue
            kind, data = sent[name]
            (msg,) = got
            assert (msg.node_id, msg.type, msg.length) == (DEVICES[name], kind, len(data))
            assert bytes(msg.data) == data.ljust(8, b"\0")
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            assert before - 10**8 <= stamp <= after, name


@pytest.mark.limit(60)
def test_a_burst_loses_nothing(ros, boards):
    count = 1000  # per board, four boards
    wheels = ("fr", "fl", "br", "bl")
    probe = Probe()
    listen_rx(probe)
    with running_node(ros, probe):
        wait_until_heard(probe, boards)
        for i in range(count):
            for name in wheels:
                boards.send(can_id(DEVICES[name], 9), i.to_bytes(4, "little"))
            if i % 10 == 9:
                time.sleep(0.008)  # about 5000 frames/s, more than the real bus can carry

        def numbers(name):
            return [
                int.from_bytes(bytes(m.data[:4]), "little")
                for m in probe.messages(f"can/{name}/rx")
                if m.type == 9
            ]

        wait_for(
            lambda: all(probe.count(f"can/{n}/rx") >= count for n in wheels),
            15.0,
            f"{count} frames from each wheel, got "
            f"{ {n: probe.count(f'can/{n}/rx') for n in wheels} }",
        )
        for name in wheels:
            assert numbers(name) == list(range(count)), name


@pytest.mark.limit(40)
def test_frames_of_the_tx_topics_appear_on_the_bus(ros, boards):
    probe = Probe()
    with running_node(ros, probe) as (_, tx):
        cases = [
            (frame(1, MOTORS, COMMAND), DRIVE_FR, COMMAND),
            (frame(4, 2, [5, 6]), can_id(4, 2), bytes([5, 6])),
            (frame(9, 18, range(4)), can_id(9, 18), bytes(range(4))),
            (frame(6, 2), can_id(6, 2), b""),  # estop
            (frame(8, 18, [1, 2, 3, 4]), can_id(8, 18), bytes([1, 2, 3, 4])),
            (frame(10, 20, []), can_id(10, 20), b""),  # the gripper's start message
        ]
        for msg, ident, data in cases:
            since = time.monotonic()
            tx.publish(msg)
            boards.wait_for_frame(ident, data, since)
        # Events are all sent, in order. The elbow's tx topic holds EVENT_DEPTH frames, so a
        # group goes out only after the one before it is on the bus.
        since = time.monotonic()
        for start in range(0, 20, EVENT_DEPTH):
            group = range(start, start + EVENT_DEPTH)
            for i in group:
                tx.publish(frame(7, 7, [i, 0, 0, 0]))
            boards.wait_for_frame(can_id(7, 7), bytes([group[-1], 0, 0, 0]), since)
        assert [d[0] for _, d in boards.frames(can_id(7, 7), since)] == list(range(20))


@pytest.mark.limit(40)
def test_an_event_burst_beyond_the_topic_depth_keeps_its_order_and_ends_with_the_newest(
    ros, boards
):
    probe = Probe()
    with running_node(ros, probe) as (_, tx):
        since = time.monotonic()
        for i in range(20):
            tx.publish(frame(7, 7, [i, 0, 0, 0]))
        boards.wait_for_frame(can_id(7, 7), bytes([19, 0, 0, 0]), since)
        settle(0.3)
        sent = [d[0] for _, d in boards.frames(can_id(7, 7), since)]
        # The topic holds EVENT_DEPTH frames: a burst faster than the driver reads loses its
        # oldest frames there, before the driver takes them. What goes out keeps its order, once
        # each, and ends with the newest.
        assert sent == sorted(set(sent)), sent
        assert sent[-1] == 19 and len(sent) >= EVENT_DEPTH, sent


@pytest.mark.limit(40)
def test_wrong_frames_are_refused(ros, boards):
    probe = Probe()
    with running_node(ros, probe) as (node, tx):
        since = time.monotonic()
        for msg in (
            frame(1, MOTORS, [9] * 6),  # too long
            frame(1, MOTORS, [9] * 4),  # too short
            frame(1, MOTORS, [9] * 5, length=9),  # more than a frame holds
            frame(1, 30, [9] * 5),  # no such type
            frame(1, 32 + MOTORS, [9] * 5),  # type does not fit in the id
            frame(20, MOTORS, [9] * 5),  # no such board
            frame(6, MOTORS, [9] * 5),  # a wheel type sent to an ODrive
        ):
            tx.publish(msg)
        # a board's topic only takes frames of that board
        tx.publish(frame(2, MOTORS, [9] * 5), board="fr")
        tx.publish(frame(9, 18, [9] * 4), board="base")
        tx.publish(frame(1, MOTORS, [9] * 5), board="elbow")
        tx.publish(frame(1, 2, [7, 7]))
        boards.wait_for_frame(HEARTBEAT_FR, bytes([7, 7]), since)
        settle(0.3)
        assert node.alive(), node.output()
        ours = {ident for _, ident, _ in list(boards.rows)}
        assert not ours & {can_id(1, 30), can_id(20, MOTORS), can_id(6, MOTORS)}, ours
        # nothing sent on the wrong board's topic got out (safe frames hold no 9)
        assert [i for _, i, d in list(boards.rows) if 9 in d] == []
        # 32 + MOTORS would wrap to the motors type of the same node
        bad = [d for _, i, d in list(boards.rows) if i < can_id(2, 0) and 9 in d]
        assert bad == []
        assert all(len(d) == 5 for _, d in boards.frames(DRIVE_FR))


@pytest.mark.limit(30)
def test_safe_frames_are_sent_at_start(ros, boards):
    with running_node(ros, Probe()):
        for ident, data in SAFE_AT_START.items():
            boards.wait_for_frame(ident, data)
        settle(0.5)
        for ident, data in SAFE_AT_START.items():
            assert {d for _, d in boards.frames(ident)} == {data}, hex(ident)
        # zero velocity only after velocity was used; the driver's own heartbeats are no safe frame
        for ident in NOT_AT_START:
            assert boards.frames(ident) == [], hex(ident)


@pytest.mark.limit(40)
def test_a_silent_command_gets_its_safe_frame(ros, boards):
    with running_node(ros, Probe()) as (_, tx):
        tx.publish(frame(1, MOTORS, COMMAND))
        tx.publish(frame(6, 13, [1] * 8))  # ODrive velocity, so that its safe frame applies
        start = boards.wait_for_frame(DRIVE_FR, COMMAND)
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            tx.publish(frame(1, MOTORS, COMMAND))
            time.sleep(0.02)
        boards.wait_for_frame(DRIVE_FR, SAFE, since=start)
        rows = boards.frames(DRIVE_FR, since=start)
        first_zero = next(i for i, (_, d) in enumerate(rows) if d == SAFE)
        assert all(d == COMMAND for _, d in rows[:first_zero])
        silence = rows[first_zero][0] - rows[first_zero - 1][0]
        assert 0.15 <= silence <= 0.6, f"safe frame after {silence:.3f} s"
        assert rows[first_zero - 1][0] - start > 0.6, "zeros while commands were still arriving"
        boards.wait_for_frame(can_id(6, 13), bytes(8), since=start)
        assert boards.frames(can_id(7, 13)) == []


@pytest.mark.limit(40)
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM], ids=["sigint", "sigterm"])
def test_safe_frames_are_sent_on_exit(ros, boards, sig):
    # a long timeout, so that only the exit can send the zeros
    with running_node(ros, Probe(), command_timeout=30.0) as (node, tx):
        boards.wait_for_frame(DRIVE_FR, SAFE)
        since = time.monotonic()
        for ident in WHEEL_SAFE:
            tx.publish(frame(ident >> 5, ident & 31, COMMAND))
        tx.publish(frame(7, 13, [1] * 8))
        for ident in WHEEL_SAFE:
            boards.wait_for_frame(ident, COMMAND, since)
        boards.wait_for_frame(can_id(7, 13), bytes([1] * 8), since)
        code = node.stop(sig)
        assert_clean_exit(code, node.output())
        for ident, data in {**WHEEL_SAFE, can_id(7, 13): bytes(8)}.items():
            boards.wait_for_frame(ident, data, since)
            assert boards.frames(ident)[-1][1] == data, hex(ident)
        assert boards.frames(can_id(6, 13)) == []  # never used


def diagnostics_of(probe):
    return [s for m in probe.messages("diagnostics") for s in m.status]


@pytest.mark.limit(30)
def test_a_connected_bus_is_not_reported_disconnected(ros, boards):
    probe = Probe()
    probe.listen("diagnostics", DiagnosticArray)
    with running_node(ros, probe):
        probe.rx.clear()
        probe.wait_for_messages("diagnostics", 2)
        assert not any(says_disconnected(s) for s in diagnostics_of(probe))


@pytest.mark.limit(40)
def test_a_missing_channel_is_reported_and_survived(ros):
    probe = Probe()
    probe.listen("diagnostics", DiagnosticArray)
    with running_node(ros, probe, channel=NO_CHANNEL) as (node, tx):
        tx.publish(frame(1, MOTORS, COMMAND))
        wait_for(
            lambda: any(says_disconnected(s) for s in diagnostics_of(probe)),
            10.0,
            "diagnostics to say disconnected",
        )
        settle(1.2)  # two attempts to reopen
        assert node.alive(), node.output()
        code = node.stop(signal.SIGINT)
        assert_clean_exit(code, node.output())


@pytest.mark.limit(30)
@pytest.mark.parametrize(
    "name,value",
    [
        ("command_timeout", -1.0),
        ("id_shift", 12),
        ("device.fr.class", "rocket"),
        ("device.fr.node_id", 64),  # does not fit in an 11 bit id
        ("rx_cpus", "[-1]"),
        ("tx_cpus", "[0,0]"),  # listed twice
    ],
)
def test_a_bad_parameter_is_refused(ros, name, value):
    probe = Probe()
    client = probe.create_client(GetState, "can_bus_can0/get_state")
    argv = node_argv(NO_CHANNEL, **{name: value})
    with ros.running(probe), NodeProcess(argv) as node:
        wait_for(
            lambda: name in node.output() or not node.alive(),
            15.0,
            f"a message about {name}",
        )
        settle(0.5)
        assert name in node.output(), node.output()
        if node.alive():
            assert state_of(probe, client) != State.PRIMARY_STATE_ACTIVE, node.output()


def reports(probe, level, text):
    return any(s.level == level and text in s.message for s in diagnostics_of(probe))


@pytest.mark.limit(30)
@pytest.mark.parametrize(
    "name,value",
    [
        ("command_timeout", 1),  # an integer where a double is declared
        ("class.wheel.motors.length", "two"),
        ("autostart", 1),
    ],
)
def test_a_parameter_of_the_wrong_type_leaves_an_unconfigured_node(ros, name, value):
    probe = Probe()
    probe.listen("diagnostics", DiagnosticArray)
    client = probe.create_client(GetState, "can_bus_can0/get_state")
    with ros.running(probe), NodeProcess(node_argv(NO_CHANNEL, **{name: value})) as node:

        def said():
            assert node.alive(), f"the node exited\n{node.output()}"
            # without autostart nothing tries to configure, so there is no error to report
            level = DiagnosticStatus.WARN if name == "autostart" else DiagnosticStatus.ERROR
            text = "not configured" if name == "autostart" else name
            return name in node.output() and reports(probe, level, text)

        wait_for(said, 15.0, f"a message and diagnostics about {name}")
        assert state_of(probe, client) == State.PRIMARY_STATE_UNCONFIGURED, node.output()


@pytest.mark.limit(30)
def test_a_refused_parameter_is_in_diagnostics(ros):
    probe = Probe()
    probe.listen("diagnostics", DiagnosticArray)
    with ros.running(probe), NodeProcess(node_argv(NO_CHANNEL, diagnostics_rate=-1.0)):
        wait_for(
            lambda: reports(probe, DiagnosticStatus.ERROR, "diagnostics_rate"),
            15.0,
            "diagnostics to name the parameter",
        )


@pytest.mark.limit(30)
def test_a_node_that_is_not_active_reports(ros):
    probe = Probe()
    probe.listen("diagnostics", DiagnosticArray)
    client = probe.create_client(ChangeState, "can_bus_can0/change_state")
    with ros.running(probe), NodeProcess(node_argv(NO_CHANNEL, autostart="false")):

        def change(transition):
            wait_for(client.service_is_ready, 10.0, "can_bus_can0/change_state")
            request = ChangeState.Request()
            request.transition.id = transition
            future = client.call_async(request)
            wait_for(future.done, 5.0, "the transition")
            assert future.result().success

        def wait_for_report(text):
            probe.rx.clear()
            wait_for(lambda: reports(probe, DiagnosticStatus.WARN, text), 10.0, text)

        wait_for_report("not configured")
        change(Transition.TRANSITION_CONFIGURE)
        wait_for_report("inactive")
        change(Transition.TRANSITION_CLEANUP)
        wait_for_report("not configured")


def resident_kb(pid):
    status = Path(f"/proc/{pid}/status").read_text()
    return int(status.split("VmRSS:")[1].split()[0])


@pytest.mark.limit(150)
def test_reconfiguring_does_not_grow_the_memory(ros, boards):
    """Stop and start the driver many times. Publishers made again at every configure were kept
    for good by rclcpp_lifecycle, about 9 kB a cycle; what is left is the middleware's."""
    probe = Probe()
    listen_rx(probe)
    client = probe.create_client(ChangeState, "can_bus_can0/change_state")
    cycle = (
        Transition.TRANSITION_DEACTIVATE,
        Transition.TRANSITION_CLEANUP,
        Transition.TRANSITION_CONFIGURE,
        Transition.TRANSITION_ACTIVATE,
    )
    with running_node(ros, probe) as running:
        process = running[0] if isinstance(running, tuple) else running

        def cycles(count):
            for _ in range(count):
                for transition in cycle:
                    request = ChangeState.Request()
                    request.transition.id = transition
                    future = client.call_async(request)
                    wait_for(future.done, 5.0, "the transition", interval=0.001)
                    assert future.result().success

        wait_for(client.service_is_ready, 10.0, "can_bus_can0/change_state")
        cycles(60)  # warm up: pools and tables reach their size
        before = resident_kb(process.proc.pid)
        cycles(300)
        per_cycle = (resident_kb(process.proc.pid) - before) / 300
        assert per_cycle < 5.0, f"{per_cycle:.1f} kB more per stop and start"
        wait_until_heard(probe, boards)  # and the topics still carry frames


def set_boards(probe, client, names, enable):
    wait_for(client.service_is_ready, 10.0, "can_bus_can0/set_boards")
    future = client.call_async(CanBoards.Request(boards=list(names), enable=enable))
    wait_for(future.done, 5.0, "can_bus_can0/set_boards")
    return future.result()


def values_of(probe):
    """The values of the newest can_bus status."""
    statuses = diagnostics_of(probe)
    return {v.key: v.value for v in statuses[-1].values} if statuses else {}


def wait_for_values(probe, condition, what):
    probe.rx.clear()
    wait_for(lambda: values_of(probe) and condition(values_of(probe)), 10.0, what)
    return values_of(probe)


def of_board(boards, node, since):
    return [(i, d) for t, i, d in list(boards.rows) if i >> 5 == node and t >= since]


class Traffic:
    """Commands to the wheels fr and fl and frames from both, every 20 ms, in a thread.

    The motors command and the heartbeat of a board go out 10 ms apart. A wheel's tx topic holds
    one frame (tx_depth 1), so of two frames published together only the second goes on.
    """

    def __init__(self, tx, boards):
        self.tx, self.boards = tx, boards
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        while not self.stop.is_set():
            for node in (1, 2):
                self.tx.publish(frame(node, MOTORS, COMMAND))
                self.boards.send(can_id(node, 1), b"\x01")
            time.sleep(0.01)
            for node in (1, 2):
                self.tx.publish(frame(node, 2, [7, 7]))
            time.sleep(0.01)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(timeout=5)


@pytest.mark.limit(60)
def test_a_stopped_board_is_left_alone_while_the_others_run(ros, boards):
    probe = Probe()
    listen_rx(probe)
    probe.listen("diagnostics", DiagnosticArray)
    client = probe.create_client(CanBoards, "can_bus_can0/set_boards")
    with running_node(ros, probe) as (node, tx), Traffic(tx, boards):
        wait_until_heard(probe, boards)
        boards.wait_for_frame(DRIVE_FR, COMMAND)
        settle(0.5)

        before = time.monotonic()
        settle(1.0)
        normal = len(boards.frames(can_id(2, MOTORS), before))

        since = time.monotonic()
        result = set_boards(probe, client, ["fr"], False)
        assert result.success and result.message == "stopped: fr", result.message
        boards.wait_for_frame(DRIVE_FR, SAFE, since)
        settle(0.2)
        quiet = time.monotonic()
        probe.rx.clear()
        settle(1.0)
        # nothing at all to fr: no command, heartbeat or safe frame (type 1 is the fake board's own)
        assert [i for i, _ in of_board(boards, 1, quiet) if i != can_id(1, 1)] == []
        # its safe frame went out once: zeros after the last command
        last = [i for i, d in of_board(boards, 1, since) if d == SAFE]
        assert last == [DRIVE_FR], last
        assert probe.count("can/fr/rx") == 0
        assert probe.count("can/fl/rx") > 20
        during = len(boards.frames(can_id(2, MOTORS), quiet))
        # Counts over one second differ a little under latest wins. Stopping fr leaves the rate
        # of fl as it was, and no safe frame reaches fl (next line).
        assert during > 0.5 * normal, f"fl got {during} commands in 1 s, {normal} before"
        assert SAFE not in [d for _, d in boards.frames(can_id(2, MOTORS), since)]

        values = wait_for_values(probe, lambda v: v["stopped"] == "fr", "stopped: fr")
        assert int(values["tx.refused_stopped"]) > 0 and int(values["rx.ignored_stopped"]) > 0
        assert "fr" not in values["silent"].split(", ")
        assert values["tx.events_refused"] == "0" and values["tx.send_failed"] == "0"
        assert values["tx.refused"] == "0"

        since = time.monotonic()
        assert set_boards(probe, client, ["fr"], True).message == "all boards running"
        boards.wait_for_frame(DRIVE_FR, COMMAND, since)
        wait_for(lambda: probe.count("can/fr/rx") > 5, 5.0, "frames of fr again")
        values = wait_for_values(probe, lambda v: v["stopped"] == "", "nothing stopped")
        assert node.alive(), node.output()


@pytest.mark.limit(40)
def test_nothing_is_replayed_when_a_board_starts(ros, boards):
    probe = Probe()
    client = probe.create_client(CanBoards, "can_bus_can0/set_boards")
    # a long timeout, so that only stop and start can send zeros
    with running_node(ros, probe, command_timeout=30.0) as (_, tx):
        boards.wait_for_frame(DRIVE_FR, SAFE)
        tx.publish(frame(6, 13, [1] * 8))  # velocity used on the shoulder only
        boards.wait_for_frame(can_id(6, 13), bytes([1] * 8))
        since = time.monotonic()
        assert set_boards(probe, client, ["shoulder", "elbow"], False).success
        boards.wait_for_frame(can_id(6, 13), bytes(8), since)
        tx.publish(frame(1, MOTORS, COMMAND))
        boards.wait_for_frame(DRIVE_FR, COMMAND, since)
        assert set_boards(probe, client, ["fr"], False).success
        boards.wait_for_frame(DRIVE_FR, SAFE, boards.wait_for_frame(DRIVE_FR, COMMAND))
        tx.publish(frame(1, MOTORS, [1, 55, 0, 0, 2]))  # refused
        tx.publish(frame(6, 7, [8, 0, 0, 0]))  # refused
        settle(0.5)
        since = time.monotonic()
        assert set_boards(probe, client, [], True).success
        boards.wait_for_frame(DRIVE_FR, SAFE, since)
        settle(0.5)
        assert [d for _, d in boards.frames(DRIVE_FR, since)] == [SAFE]
        assert of_board(boards, 6, since) == [] and of_board(boards, 7, since) == []
        assert boards.frames(can_id(7, 13)) == []  # never used, so no safe frame at all


@pytest.mark.limit(60)
def test_the_choice_of_boards_holds_across_deactivate_and_activate(ros, boards):
    probe = Probe()
    client = probe.create_client(CanBoards, "can_bus_can0/set_boards")
    change = probe.create_client(ChangeState, "can_bus_can0/change_state")
    probe.listen("diagnostics", DiagnosticArray)

    def transition(which):
        request = ChangeState.Request()
        request.transition.id = which
        future = change.call_async(request)
        wait_for(future.done, 5.0, "the transition")
        assert future.result().success

    with running_node(ros, probe):
        boards.wait_for_frame(DRIVE_FR, SAFE)
        refused = set_boards(probe, client, ["fl", "nose", "tail"], False)
        assert not refused.success
        assert "nose" in refused.message and "tail" in refused.message, refused.message
        wait_for_values(probe, lambda v: v["stopped"] == "", "nothing changed")
        assert set_boards(probe, client, ["fr"], False).success
        transition(Transition.TRANSITION_DEACTIVATE)
        assert set_boards(probe, client, ["bl"], False).success  # while not active
        wait_for_values(probe, lambda v: v["stopped"] == "fr,bl", "the choice while inactive")
        settle(0.2)
        since = time.monotonic()
        transition(Transition.TRANSITION_ACTIVATE)
        boards.wait_for_frame(can_id(2, MOTORS), SAFE, since)
        settle(0.5)
        transition(Transition.TRANSITION_DEACTIVATE)
        settle(0.3)
        assert of_board(boards, 1, since) == [] and of_board(boards, 4, since) == []
        transition(Transition.TRANSITION_CLEANUP)
        transition(Transition.TRANSITION_CONFIGURE)
        transition(Transition.TRANSITION_ACTIVATE)
        since = time.monotonic()
        result = set_boards(probe, client, [], False)
        assert result.message == "stopped: " + ",".join(DEVICES), result.message


@pytest.mark.limit(40)
def test_boards_left_out_of_start_boards_hear_nothing(ros, boards):
    probe = Probe()
    client = probe.create_client(CanBoards, "can_bus_can0/set_boards")
    since = time.monotonic()
    with running_node(ros, probe, start_boards="[fr,fl]") as (node, _):
        boards.wait_for_frame(can_id(2, MOTORS), SAFE, since)
        settle(0.5)
        sent_to = {i >> 5 for _, i, _ in list(boards.rows)}
        assert sent_to == {1, 2}, sent_to
        since = time.monotonic()
        assert set_boards(probe, client, ["base"], True).success
        boards.wait_for_frame(can_id(8, 18), bytes(4), since)
        code = node.stop(signal.SIGINT)
        assert_clean_exit(code, node.output())


@pytest.mark.limit(30)
def test_an_unknown_board_in_start_boards_is_refused(ros):
    probe = Probe()
    probe.listen("diagnostics", DiagnosticArray)
    with ros.running(probe), NodeProcess(node_argv(NO_CHANNEL, start_boards="[fr,nose]")):
        wait_for(
            lambda: reports(probe, DiagnosticStatus.ERROR, "start_boards: unknown board nose"),
            15.0,
            "diagnostics to name the board",
        )


@pytest.mark.limit(40)
def test_the_tx_topic_of_a_board_keeps_the_newest_frame_unless_the_board_takes_events(ros, boards):
    probe = Probe()
    with running_node(ros, probe):

        def parameter(name):
            request = GetParameters.Request(names=[name])
            answer = probe.call(GetParameters, "can_bus_can0/get_parameters", request)
            return answer.values[0].integer_value if answer.values else None

        def depth(board):
            # Discovery leaves the queue depth out (the graph shows 0 for every subscription),
            # so read the parameter the subscription's KeepLast is made from: the board's own
            # tx_depth, or the driver's for a board that sets none.
            own = parameter(f"device.{board}.tx_depth")
            return own if own else parameter("tx_depth")

        # tx_depth of configs/can/driver.yaml, and of nodes.yaml for the boards that name their own
        assert {name: depth(name) for name in ("fr", "wrist", "shoulder", "gripper")} == {
            "fr": 1,
            "wrist": 1,
            "shoulder": 4,
            "gripper": 4,
        }


@pytest.mark.limit(40)
def test_a_burst_of_commands_ends_with_the_newest_and_the_count_is_reported(ros, boards):
    probe = Probe()
    probe.listen("diagnostics", DiagnosticArray)
    # a long timeout, so that no safe frame follows the burst
    with running_node(ros, probe, command_timeout=30.0) as (_, tx):
        boards.wait_for_frame(DRIVE_FR, SAFE)
        since = time.monotonic()
        for value in range(1, 101):
            tx.publish(frame(1, MOTORS, [value, 0, 0, 0, 1]))
        boards.wait_for_frame(DRIVE_FR, bytes([100, 0, 0, 0, 1]), since)
        settle(0.5)
        sent = [d[0] for _, d in boards.frames(DRIVE_FR, since)]
        assert sent[-1] == 100 and sent == sorted(sent), sent  # the newest last, none out of order
        values = wait_for_values(
            probe, lambda v: "tx.replaced" in v, "the count of replaced commands"
        )
        assert values["tx.replaced"].isdigit()


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    ("name", "file"),
    [
        ("command_timeout", "driver.yaml"),
        ("rx_topic", "names.yaml"),
        ("stats_rate", "driver.yaml"),
        ("dump_service", "names.yaml"),
        ("devices", "nodes.yaml"),
        ("channel", "buses.yaml"),
    ],
)
def test_a_node_without_a_parameter_stays_unconfigured_and_names_it_and_its_file(
    name, file, tmp_path
):
    tree = yaml.safe_load(full(DRIVER_FILE).read_text())
    for block in tree.values():
        block["ros__parameters"].pop(name, None)
    only = tmp_path / "without.yaml"
    only.write_text(yaml.dump(tree, Dumper=PlainYaml, sort_keys=False))  # ROS refuses aliases
    executable = Path(get_package_prefix("rover_can_bus")) / "lib" / "rover_can_bus" / "can_bus"
    argv = [str(executable), "--ros-args", *node_args(DRIVER), "--params-file", str(only)]
    said = f"parameter {name} is not set; it belongs in configs/can/{file}"
    with NodeProcess(argv) as node:
        wait_for(
            lambda: said in node.output() or not node.alive(),
            15.0,
            f"the node to name {name} and {file}",
        )
        assert said in node.output(), node.output()
        assert node.alive(), node.output()
