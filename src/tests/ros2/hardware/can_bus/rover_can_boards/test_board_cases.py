"""The board cases of support/board_cases against the board nodes of rover_can_boards: the frames of
each book on can/<board>/rx become the state on hw/<board>/state, and, with accept_commands true,
the commands on hw/<board>/command become the frames on can/<board>/tx. The books are today's
cases; their `views` name the new field of each value. What the books keep for the control packages
(a command above 1, the lock after the start, a stale command, the ODrive start sequence) and for
the heartbeat is not asked of a board node and is left out. A fake CAN driver feeds the topics."""

import math

import pytest
from board_case_book import BOARDS, BoardCaseBook
from board_case_nodes import can_frame
from board_node_files import board_argv, board_parameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import (
    BoardHeartbeat,
    CanFrame,
    OdriveAxisCommand,
    OdriveAxisState,
    Stm32BoardCommand,
    Stm32BoardState,
)
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
STM32 = tuple(b for b in BOARDS if b not in ("shoulder", "elbow"))
QUIET = 0.15  # s a node gets to answer a frame that should give nothing


class BoardSide(Probe):
    """The CAN driver's side of one board node and the users of its topics: feeds
    can/<board>/rx, records the state, the health and the frames the node sends, and sends commands
    and the brake."""

    def __init__(self, board):
        super().__init__(f"{board}_cases")
        self.board = board
        self.odrive = board in ("shoulder", "elbow")
        self.state_type = OdriveAxisState if self.odrive else Stm32BoardState
        self.command_type = OdriveAxisCommand if self.odrive else Stm32BoardCommand
        self.feed = self.create_publisher(CanFrame, f"can/{board}/rx", 100)
        self.command = self.create_publisher(self.command_type, f"hw/{board}/command", 10)
        self.brake = self.create_publisher(Bool, "safety/brake", LATCHED)
        self.listen(f"hw/{board}/state", self.state_type, 100)
        self.listen(f"hw/{board}/health", BoardHeartbeat, LATCHED)
        self.listen(f"can/{board}/tx", CanFrame, 1000)

    def ready(self, commands=True):
        """The node answered with its health and hears this side's topics."""
        heard = self.feed.get_subscription_count() > 0
        if commands:
            heard = heard and self.command.get_subscription_count() > 0
        return bool(self.messages(f"hw/{self.board}/health")) and heard

    def states(self):
        return self.messages(f"hw/{self.board}/state")

    def sent(self, types):
        """The (type, bytes) of the frames the node sent of these types, in order."""
        return [
            (f.type, bytes(f.data[: f.length]))
            for f in self.messages(f"can/{self.board}/tx")
            if f.type in types
        ]


def started(board, tmp_path, **more):
    """A running node and the side that feeds it, once both see each other."""
    side = BoardSide(board)
    node = NodeProcess(board_argv(board, tmp_path, **more))
    return side, node


def same(got, wanted):
    if isinstance(wanted, bool):
        wanted = int(wanted)
    if isinstance(wanted, float) and math.isnan(wanted):
        return isinstance(got, float) and math.isnan(got)
    return math.isclose(got, wanted, rel_tol=1e-6, abs_tol=1e-9)


def field_of(state, path):
    value = state
    for part in path.split("."):
        value = getattr(value, part)
    return value


def checks(book, expect):
    """[(new field, wanted)] of an expected message of the book; what the views name as health or
    as the board's own name is not a state field."""
    found = []
    for message, rows in expect.items():
        for row in rows:
            items = enumerate(row) if isinstance(row, list) else row.items()
            for key, wanted in items:
                if key == "stamp":
                    found.append(("stamp", tuple(wanted)))
                    continue
                target = book.views.get(f"{message}.{key}")
                if target and target != "board" and not target.startswith("health"):
                    found.append((target, wanted))
    return found


def partners(board):
    """{type: [(type, length)]}: the other rx frames of each frame's group, the frames with its
    period. The node publishes a group's state once all of them arrived."""
    values = board_parameters(board)
    frames = {
        values[f"rx.{name}.type"]: (
            values.get(f"rx.{name}.period", 0.0),
            values[f"rx.{name}.length"],
        )
        for name in values.get("rx_frames", [])
    }
    return {
        kind: [
            (other, length)
            for other, (p, length) in frames.items()
            if other != kind and p == period
        ]
        for kind, (period, _) in frames.items()
        if period > 0.0
    }


def frame_problems(side, book, case, rest=()):
    """Why the node's state is not the one of the case, empty when it is. `rest` are the other
    frames of the case's group, sent as zeros after it so the node publishes."""
    before = len(side.states())
    side.feed.publish(can_frame(book.node_id, case.type, case.data, case.stamp))
    if case.expect:
        for kind, length in rest:
            side.feed.publish(can_frame(book.node_id, kind, bytes(length), case.stamp))
    if not case.expect:
        settle(QUIET)
        return [f"{case.id}: a state came out"] if len(side.states()) > before else []
    try:
        wait_for(lambda: len(side.states()) > before, 5.0, case.id)
    except AssertionError:
        return [f"{case.id}: no state"]
    if rest:
        settle(QUIET)  # a group held from before comes out first; the case's state is the last
    state = side.states()[-1]
    problems = []
    for path, wanted in checks(book, case.expect):
        if path == "stamp":
            got = (state.header.stamp.sec, state.header.stamp.nanosec)
            ok = got == wanted
        else:
            got = field_of(state, path)
            ok = same(got, wanted)
        if not ok:
            problems.append(f"{case.id}: {path} is {got}, the book says {wanted}")
    return problems


@pytest.mark.parametrize("board", BOARDS)
@pytest.mark.limit(120)
def test_the_frames_of_the_book_give_the_state_the_views_name(ros, tmp_path, board):
    book = BoardCaseBook.of(board)
    side, node = started(board, tmp_path)
    problems = []
    with ros.running(side), node:
        wait_for(lambda: side.ready(commands=False), 10.0, "the node")
        groups = partners(board)
        for case in book.rx:
            problems += frame_problems(side, book, case, groups.get(case.type, ()))
        assert node.alive(), node.output()
    assert not problems, "\n".join(problems)


def commands_of(book, case):
    """The command message of a case of the book through the views, None for a case that asks
    something the board node does not."""
    views = {
        k.split(".", 1)[1]: v
        for k, v in book.views.items()
        if k.split(".")[0].endswith(("Duty", "Command"))
    }
    command = {k: v for k, v in case.command.items() if k != "count"}
    if not command or any(k not in views for k in command):
        return None
    refused_here = any(isinstance(v, float) and math.isnan(v) for v in command.values())
    if not case.expect and not refused_here:
        return None  # a refusal the control package makes (above 1, lock, age), not the node
    return {views[k]: v for k, v in command.items()}


def duty_message(values):
    message = Stm32BoardCommand()
    message.motor1.duty = float("nan")
    message.motor2.duty = float("nan")
    for path, value in values.items():
        motor, field = path.split(".")
        setattr(getattr(message, motor), field, float(value))
    return message


def send_and_collect(side, message, repeat, types, want):
    """Sends the command `repeat` times, each after the node took the one before, and returns the
    frames of `types` the node sent for it."""
    before = len(side.sent(types))
    for turn in range(repeat):
        side.command.publish(message)
        if want:
            wait_for(lambda t=turn: len(side.sent(types)) > before + t, 5.0, "a frame")
    if not want:
        settle(QUIET)
    return side.sent(types)[before:]


@pytest.mark.parametrize("board", STM32)
@pytest.mark.limit(120)
def test_the_commands_of_the_book_give_the_bytes_of_the_book(ros, tmp_path, board):
    book = BoardCaseBook.of(board, inverted=False)
    types = {f.type for case in book.tx for f in case.expect}
    side, node = started(board, tmp_path, accept_commands=True)
    problems = []
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        for case in book.tx:
            values = commands_of(book, case)
            if values is None:
                continue
            repeat = int(case.command.get("count", 1))
            wanted = [(f.type, f.data) for f in case.expect]
            got = send_and_collect(side, duty_message(values), repeat, types, bool(wanted))
            got = got[-len(wanted) :] if wanted else got
            if got != wanted:
                problems.append(f"{case.id}: sent {[(t, d.hex()) for t, d in got]}")
        assert node.alive(), node.output()
    assert not problems, "\n".join(problems)


def odrive_message(**values):
    message = OdriveAxisCommand()
    message.requested_state = message.control_mode = message.input_mode = -1
    message.input_position = message.velocity_feedforward = message.input_velocity = float("nan")
    for name, value in values.items():
        setattr(message, name, value)
    return message


# an ODrive command and the frames it gives (the CANSimple bytes of support/board_cases/odrive.yaml)
ODRIVE = [
    ("velocity", {"input_velocity": 100.0}, [(13, "0000c84200000000")]),
    ("negative velocity", {"input_velocity": -50.0}, [(13, "000048c200000000")]),
    ("position", {"input_position": 50.0, "velocity_feedforward": 0.0}, [(12, "0000484200000000")]),
    (
        "position with feed forward",
        {"input_position": 50.0, "velocity_feedforward": 1.0},
        [(12, "00004842e8030000")],
    ),
    (
        "position holds the velocity back",
        {
            "input_position": 50.0,
            "velocity_feedforward": 0.0,
            "input_velocity": 3.0,
        },
        [(12, "0000484200000000")],
    ),
    ("position without feed forward is refused", {"input_position": 50.0}, []),
    ("closed loop", {"requested_state": 8}, [(7, "08000000")]),
    ("mode", {"control_mode": 2, "input_mode": 1}, [(11, "0200000001000000")]),
    ("mode with one number is refused", {"control_mode": 2}, []),
    ("estop", {"estop": True}, [(2, "")]),
    (
        "all in the order of the frames",
        {
            "estop": True,
            "requested_state": 8,
            "control_mode": 2,
            "input_mode": 1,
            "input_velocity": 100.0,
        },
        [(2, ""), (7, "08000000"), (11, "0200000001000000"), (13, "0000c84200000000")],
    ),
    (
        "a value that does not fit is refused",
        {"input_position": 1e39, "velocity_feedforward": 0.0},
        [],
    ),
    ("nothing set sends nothing", {}, []),
]


@pytest.mark.parametrize("board", ("shoulder", "elbow"))
@pytest.mark.limit(120)
def test_an_odrive_command_gives_its_canSimple_frames_in_order(ros, tmp_path, board):
    types = {2, 7, 11, 12, 13}
    side, node = started(board, tmp_path, accept_commands=True)
    problems = []
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        for name, values, wanted in ODRIVE:
            wanted = [(t, bytes.fromhex(d)) for t, d in wanted]
            got = send_and_collect(side, odrive_message(**values), 1, types, bool(wanted))
            if got != wanted:
                problems.append(f"{name}: sent {[(t, d.hex()) for t, d in got]}")
        assert node.alive(), node.output()
    assert not problems, "\n".join(problems)


@pytest.mark.parametrize("board", ("fr", "wrist", "shoulder"))
@pytest.mark.limit(120)
def test_commands_are_not_read_while_accept_commands_is_false(ros, tmp_path, board):
    side, node = started(board, tmp_path, accept_commands=False)
    with ros.running(side), node:
        wait_for(lambda: bool(side.messages(f"hw/{board}/health")), 10.0, "the node")
        message = (
            odrive_message(input_velocity=1.0)
            if side.odrive
            else duty_message({"motor1.duty": 0.5, "motor2.duty": 0.5})
        )
        side.command.publish(message)
        settle(0.5)
        assert node.alive(), node.output()
        assert side.sent({9, 18, 13}) == []
        assert side.command.get_subscription_count() == 0


# the safe frame of a class: the type and the bytes
SAFE = {"fr": (9, "0000000000"), "wrist": (18, "00000000"), "base": (18, "00000000")}


@pytest.mark.parametrize("board", sorted(SAFE))
@pytest.mark.limit(120)
def test_the_brake_sends_the_safe_frame_once_and_for_each_command(ros, tmp_path, board):
    kind, text = SAFE[board]
    safe = [(kind, bytes.fromhex(text))]
    side, node = started(board, tmp_path, accept_commands=True)
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        side.brake.publish(Bool(data=True))
        wait_for(lambda: side.sent({kind}) == safe, 5.0, "the safe frame at the brake")
        settle(QUIET)
        assert side.sent({kind}) == safe  # once, not repeated
        message = duty_message({"motor1.duty": 0.5, "motor2.duty": 0.5})
        side.command.publish(message)
        wait_for(lambda: side.sent({kind}) == safe * 2, 5.0, "the safe frame for a command")
        side.brake.publish(Bool(data=False))
        settle(QUIET)
        side.command.publish(message)
        wait_for(lambda: len(side.sent({kind})) == 3, 5.0, "the command after the release")
        assert side.sent({kind})[-1] != safe[0]
        assert node.alive(), node.output()


@pytest.mark.limit(120)
def test_the_brake_is_heard_with_commands_off_too(ros, tmp_path):
    side, node = started("fr", tmp_path)
    with ros.running(side), node:
        wait_for(lambda: bool(side.messages("hw/fr/health")), 10.0, "the node")
        side.brake.publish(Bool(data=True))
        wait_for(lambda: side.sent({9}) == [(9, bytes(5))], 5.0, "the safe frame")


@pytest.mark.limit(120)
def test_an_odrive_brake_sends_the_zero_velocity_only_after_a_velocity_was_sent(ros, tmp_path):
    zero = [(13, bytes(8))]
    side, node = started("shoulder", tmp_path, accept_commands=True)
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        side.brake.publish(Bool(data=True))
        settle(QUIET)
        assert side.sent({13}) == []  # position control may be on: a velocity zero would move it
        side.brake.publish(Bool(data=False))
        settle(QUIET)
        side.command.publish(odrive_message(input_velocity=3.0))
        wait_for(lambda: len(side.sent({13})) == 1, 5.0, "the velocity")
        side.brake.publish(Bool(data=True))
        wait_for(lambda: side.sent({13})[1:] == zero, 5.0, "the zero velocity at the brake")


@pytest.mark.limit(60)
def test_the_steering_end_stop_of_a_wheel_goes_out_as_its_own_frame(ros, tmp_path):
    side, node = started("fr", tmp_path)
    command = Stm32BoardCommand(end_zero=3000, end_invert=1, end_limit=0)
    command.motor1.duty = command.motor2.duty = math.nan
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        side.command.publish(command)
        wait_for(lambda: side.sent((10,)), 5.0, "the steer_end frame")
        assert side.sent((10, 9)) == [(10, bytes.fromhex("b80b0100"))]
