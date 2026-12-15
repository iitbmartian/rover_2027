"""The board case books (support/board_cases) against today's nodes: frames in and values out
(board_sensor_node), commands in and frame bytes out (board_actuator_node). Each board runs its
cases in order on one node, and every case that differs lists its own mismatch."""

import math

import pytest
from board_case_book import BOARDS, BoardCaseBook
from board_case_nodes import actuator_argv, can_frame, sensor_argv
from rcl_interfaces.srv import GetParameters
from rclpy.duration import Duration
from rover_msgs.msg import (
    ArmCommand,
    BaseCommand,
    BaseReadings,
    CanFrame,
    OdriveStatus,
    WheelBoardState,
    WheelLimitEvent,
    WristCommand,
    WristReadings,
)
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8MultiArray

pytestmark = pytest.mark.ros

# message name of a book -> (topic of a board, type)
OUTPUTS = {
    "WheelBoardState": ("hw/drive/{board}/wheel_state", WheelBoardState),
    "WheelLimitEvent": ("hw/drive/{board}/limit", WheelLimitEvent),
    "WristReadings": ("wrist_readings", WristReadings),
    "BaseReadings": ("base_readings", BaseReadings),
    "ls_base": ("ls_base", Int8MultiArray),
    "OdriveStatus": ("hw/arm/{board}/odrive_status", OdriveStatus),
}
# a frame of each class that gives one message of a known topic and changes no state of the node
SENTINEL = {
    "wheel": (4, bytes(8), "WheelBoardState"),
    "wrist": (2, bytes(8), "WristReadings"),
    "base": (2, bytes(6), "BaseReadings"),
    "odrive": (1, bytes([0, 0, 0, 0, 1, 0]), "OdriveStatus"),
}
SENSOR_BOARDS = BOARDS
WHEELS = ("fr", "fl", "br", "bl")
TWO_PI = 2 * math.pi


def differs(message, name, expected):
    """Why the published message is not the expected values, empty when it is."""
    if isinstance(expected, list):  # ls_base: the switches in the order of its data
        got = list(message.data)
        return "" if got == list(expected) else f"data is {got!r}, expected {expected!r}"
    for key, want in expected.items():
        if key == "stamp":
            got = (message.header.stamp.sec, message.header.stamp.nanosec)
            want = tuple(want)
        elif name == "ls_base":
            got, want = list(message.data), list(want)
        else:
            got = getattr(message, key)
        if isinstance(want, float):
            same = (
                math.isnan(got)
                if math.isnan(want)
                else got == pytest.approx(want, rel=1e-6, abs=1e-6)
            )
        else:
            same = got == want
        if not same:
            return f"{key} is {got!r}, expected {want!r}"
    return ""


def _output_topic(name, board):
    return OUTPUTS[name][0].format(board=board)


class Readings(Probe):
    """The CAN driver's side of one sensor node and the readers of what it publishes."""

    def __init__(self, book):
        super().__init__(f"{book.board}_readings")
        self.book = book
        self.feed = self.create_publisher(CanFrame, f"can/{book.board}/rx", 100)
        self.names = sorted(
            {n for c in book.rx for n in c.expect} | {SENTINEL[book.board_class][2]}
        )
        for name in self.names:
            topic, kind = OUTPUTS[name]
            self.listen(topic.format(board=book.board), kind, 1000)

    def topic(self, name):
        return _output_topic(name, self.book.board)

    def ready(self):
        found = self.feed.get_subscription_count()
        return found and all(self.count_publishers(self.topic(n)) for n in self.names)

    def case(self, case):
        """The mismatches of one case, found by feeding its frame and then the sentinel."""
        before = {n: self.count(self.topic(n)) for n in self.names}
        kind, data, last = SENTINEL[self.book.board_class]
        self.feed.publish(can_frame(self.book.node_id, case.type, case.data, case.stamp))
        self.feed.publish(can_frame(self.book.node_id, kind, data))
        want = {n: len(case.expect.get(n, [])) + (n == last) for n in self.names}
        wait_for(
            lambda: self.count(self.topic(last)) - before[last] >= want[last],
            10.0,
            f"the sentinel after {case.id}",
        )
        settle(0.05)
        found = []
        for name in self.names:
            new = self.messages(self.topic(name))[before[name] :]
            if len(new) != want[name]:
                found.append(f"{case.id}: {len(new)} {name} messages, expected {want[name]}")
                continue
            for message, expected in zip(new, case.expect.get(name, []), strict=False):
                if reason := differs(message, name, expected):
                    found.append(f"{case.id}: {name} {reason}")
        return found


def sensor_params(book):
    return {"config_hash": book.meta["config_hash"]} if book.board_class == "wheel" else {}


@pytest.mark.parametrize("board", SENSOR_BOARDS)
@pytest.mark.limit(120)
def test_frames_give_the_values_of_the_book(ros, board):
    book = BoardCaseBook.of(board)
    bench = Readings(book)
    with ros.running(bench), NodeProcess(sensor_argv(board, **sensor_params(book))) as node:
        wait_for(bench.ready, 20.0, f"the sensor node of {board}")
        bench.call(GetParameters, f"/{board}_sensor/get_parameters", GetParameters.Request(), 10.0)
        problems = [p for case in book.rx for p in bench.case(case)]
        assert node.alive(), node.output()
    assert not problems, "\n".join(problems)


def wheel_command(board, command):
    """The JointState of hw/drive/<board>/duty: both joints, or the joints the case names (a
    name starting with other is taken as it is)."""
    values = [command.get("drive", 0.0), command.get("steer", 0.0)]
    names = command.get("joints", ["drive", "steer"])
    names = [j if j.startswith("other") else f"{board}_{j}" for j in names]
    return JointState(name=names, effort=[float(v) for v in values[: len(names)]])


def arm_command(book, command):
    """The command message of the node of a wrist, base or ODrive board."""
    fields = {
        k: v for k, v in command.items() if k not in ("age", "vel_turns", "pos_turns", "count")
    }
    if book.board_class == "odrive":
        axis = book.meta["axis"]
        fields = {"pos_vel": command["pos_vel"]}
        fields[f"vel{axis}"] = command.get("vel_turns", 0.0) * TWO_PI
        fields[f"pos{axis}"] = command.get("pos_turns", 0.0) * TWO_PI
        return ArmCommand(**fields)
    return (WristCommand if book.board_class == "wrist" else BaseCommand)(**fields)


class Actuation(Probe):
    """The CAN driver's side of one actuator node: its tx frames, and what feeds its command."""

    def __init__(self, book):
        super().__init__(f"{book.board}_actuation")
        self.book = book
        board = book.board
        self.status = ""
        kinds = {
            "wheel": (JointState, f"hw/drive/{board}/duty"),
            "wrist": (WristCommand, "wrist_commands"),
            "base": (BaseCommand, "base_commands"),
            "odrive": (ArmCommand, "arm_position_commands"),
        }
        kind, self.command_topic = kinds[book.board_class]
        self.commands = self.create_publisher(kind, self.command_topic, 10)
        self.listen(f"can/{board}/tx", CanFrame, 1000)
        if book.board_class == "odrive":
            self.report = self.create_publisher(OdriveStatus, f"hw/arm/{board}/odrive_status", 100)
            self.create_timer(0.1, self.beat)

    def beat(self):
        if self.status == "ready":
            msg = OdriveStatus(axis=self.book.board, axis_state=8, ready=True)
            msg.header.stamp = self.get_clock().now().to_msg()
            self.report.publish(msg)

    def frames(self):
        return [
            (m.type, bytes(m.data[: m.length])) for m in self.messages(f"can/{self.book.board}/tx")
        ]

    def ready(self):
        return self.commands.get_subscription_count() and self.count_publishers(
            f"can/{self.book.board}/tx"
        )

    def message(self, command):
        if self.book.board_class == "wheel":
            return wheel_command(self.book.board, command)
        msg = arm_command(self.book, command)
        age = command.get("age", 0.0)
        if age:
            msg.header.stamp = (self.get_clock().now() - Duration(seconds=age)).to_msg()
        return msg

    def send(self, command, expected):
        """Publish the command (count times) and wait for the frames it gives."""
        times = int(command.get("count", 1))
        for _ in range(times):
            before = len(self.frames())
            self.commands.publish(self.message(command))
            if expected:
                wait_for(lambda b=before: len(self.frames()) > b, 10.0, "a frame")
        settle(0.3 if not expected or self.book.board_class == "odrive" else 0.0)

    def case(self, case):
        """The mismatches of one case: the frames it gave against the frames of the book."""
        self.status = case.status or self.status
        settle(case.wait)
        start = len(self.frames())
        if case.first_frames:
            wait_for(lambda: len(self.frames()) >= start + case.first_frames, 10.0, case.id)
        else:
            self.send(case.command, case.expect)
        got = self.frames()[start:]
        if case.only:
            got = [f for f in got if f[0] in case.only]
        want = [(f.type, f.data) for f in case.expect]
        if case.first_frames:
            got = got[: case.first_frames]
        elif int(case.command.get("count", 1)) > 1:
            got = got[-len(want) :]
        if got != want:
            seen = [(kind, data.hex()) for kind, data in got]
            return [f"{case.id}: frames {seen}, expected {[(k, d.hex()) for k, d in want]}"]
        return []


def actuator_ready(bench, board):
    wait_for(bench.ready, 20.0, f"the actuator node of {board}")
    bench.call(GetParameters, f"/{board}_actuator/get_parameters", GetParameters.Request(), 10.0)
    settle(0.3)


@pytest.mark.parametrize("board", BOARDS)
@pytest.mark.limit(180)
def test_commands_give_the_frames_of_the_book(ros, board):
    book = BoardCaseBook.of(board)
    bench = Actuation(book)
    with ros.running(bench), NodeProcess(actuator_argv(board)) as node:
        actuator_ready(bench, board)
        problems = [p for case in book.tx for p in bench.case(case)]
        assert node.alive(), node.output()
    assert not problems, "\n".join(problems)
    assert {m.node_id for m in bench.messages(f"can/{board}/tx")} <= {book.node_id}
