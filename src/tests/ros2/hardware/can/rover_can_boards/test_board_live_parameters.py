"""The live parameters of a board node: a live value acts at once, a restart value sends the board's
stop, rebuilds the node's parts once for a burst of changes and holds commands back until a zero
command arrives, and a wrong value is refused with its reason and changes nothing."""

import pytest
from board_case_book import BoardCaseBook
from board_case_nodes import can_frame
from board_node_files import board_argv
from board_replies import BoardReplies, health_of, wait_for_ready
from configs_values import CONFIG
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import (
    BoardHeartbeat,
    CanFrame,
    OdriveBoardCommand,
    OdriveBoardState,
    Stm32BoardCommand,
    Stm32BoardState,
)
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
DELAY = 0.2  # s, restart_delay of the nodes under test
NEXT_STATE = "state_next"
NAN = float("nan")


def duty(first, second):
    message = Stm32BoardCommand()
    message.motor1.duty = first
    message.motor2.duty = second
    return message


def velocity(value):
    message = OdriveBoardCommand()
    message.requested_state = message.control_mode = message.input_mode = -1
    message.input_velocity = value
    message.input_position = float("nan")
    return message


# per board: the state and command types, the frame the command goes out in and its stop bytes, a
# command that moves and the zero command
CASES = {
    "fr": {
        "state": Stm32BoardState,
        "command": Stm32BoardCommand,
        "type": 9,
        "stop": b"\0" * 5,
        "moving": lambda: duty(0.5, 0.5),
        "zero": lambda: duty(0.0, 0.0),
    },
    "shoulder": {
        "state": OdriveBoardState,
        "command": OdriveBoardCommand,
        "type": 13,
        "stop": b"\0" * 8,
        "moving": lambda: velocity(5.0),
        "zero": lambda: velocity(0.0),
    },
}


def cycle_of(board):
    """The CanFrames a board sends in one cycle that give a state: both sensor frames of an STM32
    board, the heartbeat of an ODrive axis."""
    if board in ("shoulder", "elbow"):
        book = BoardCaseBook.of(board)
        found = {c.type: c for c in reversed(book.rx) if c.expect}.values()
        return [can_frame(book.node_id, c.type, c.data, c.stamp) for c in found]
    node = CONFIG.node(board).node_id
    return [can_frame(node, kind, bytes(8)) for kind in (12, 13)]  # motor1_sensors, motor2_sensors


class LiveSide(Probe):
    """The CAN driver's side of one board node: feeds can/<board>/rx, records the frames the node
    sends, its state on the old and the new state topic and its health, sends commands, and calls
    its dump and parameter services."""

    def __init__(self, board):
        super().__init__(f"{board}_live_probe")
        self.board = board
        self.case = CASES[board]
        self.node = f"{board}_board"
        self.feed = self.create_publisher(CanFrame, f"can/{board}/rx", 100)
        self.command = self.create_publisher(self.case["command"], f"hw/{board}/command", 10)
        self.listen(f"hw/{board}/state", self.case["state"], 100)
        self.listen(f"hw/{board}/{NEXT_STATE}", self.case["state"], 100)
        self.listen(f"hw/{board}/health", BoardHeartbeat, LATCHED)
        self.listen(f"can/{board}/tx", CanFrame, 1000)
        self.replies = BoardReplies(self, board)  # the board is ready, as long as it answers

    def ready(self):
        """The node hears this side and says its board is ready: commands pass."""
        heard = self.feed.get_subscription_count() > 0 and self.command.get_subscription_count() > 0
        health = health_of(self, self.board)
        return heard and health is not None and health.ready

    def frames(self, kind):
        """The bytes of the frames of this type the node sent, in order."""
        return [
            bytes(f.data[: f.length])
            for f in self.messages(f"can/{self.board}/tx")
            if f.type == kind
        ]

    def dump(self):
        """A restart of the node builds this service again and loses a question that is under way,
        so one without an answer is asked again."""
        answers = []

        def asked():
            try:
                answer = self.call(Trigger, f"{self.node}/dump", Trigger.Request(), timeout=1.0)
            except AssertionError:
                return False
            answers.append(answer)
            return True

        wait_for(asked, 5.0, f"the answer of {self.node}/dump")
        assert answers[0].success
        return answers[0].message

    def dump_value(self, key):
        """The text after `key` on its line of the dump."""
        for line in self.dump().splitlines():
            if line.startswith(f"  {key} "):
                return line[len(key) + 3 :]
        raise AssertionError(f"no line {key} in the dump")

    def set(self, **values):
        """Sets each parameter in turn (a dotted name as name__part); the last result."""
        kinds = {
            bool: ("bool_value", ParameterType.PARAMETER_BOOL),
            int: ("integer_value", ParameterType.PARAMETER_INTEGER),
            float: ("double_value", ParameterType.PARAMETER_DOUBLE),
            str: ("string_value", ParameterType.PARAMETER_STRING),
        }
        result = None
        for name, value in values.items():
            field, kind = kinds[type(value)]
            item = Parameter(
                name=name.replace("__", "."), value=ParameterValue(type=kind, **{field: value})
            )
            request = SetParameters.Request(parameters=[item])
            result = self.call(SetParameters, f"{self.node}/set_parameters", request).results[0]
        return result


def started(board, tmp_path):
    side = LiveSide(board)
    node = NodeProcess(board_argv(board, tmp_path, accept_commands=True, restart_delay=DELAY))
    return side, node


def moves(case, frame):
    return frame != case["stop"] and any(frame)


def sent_after_restart(side, mark):
    return side.frames(side.case["type"])[mark:]


@pytest.mark.limit(90)
def test_a_live_value_acts_at_once_and_starts_no_restart(ros, tmp_path):
    side, node = started("fr", tmp_path)
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")

        def requests():
            return len(side.frames(2))

        before = requests()
        settle(0.6)
        slow = requests() - before
        assert side.set(heartbeat__period=0.02).successful
        before = requests()
        settle(0.6)
        assert requests() - before > 2 * slow

        def reports():
            return len(side.messages("hw/fr/health"))

        # each reply of the board is a report too: a slow request keeps those few
        assert side.set(heartbeat__period=0.5).successful
        before = reports()
        settle(1.2)
        slow = reports() - before
        assert side.set(health_period=0.05).successful
        before = reports()
        settle(1.2)
        assert reports() - before > 3 * max(slow, 1)

        assert side.set(heartbeat__timeout=0.7).successful
        assert side.dump_value("heartbeat.timeout") == "0.7 s"
        assert side.set(diagnostics_rate=10.0).successful
        assert side.set(restart_delay=0.3).successful
        assert side.dump_value("restart_delay") == "0.3 s"
        settle(0.6)
        assert side.dump_value("restarts") == "0"
        assert node.alive(), node.output()


@pytest.mark.parametrize("board", sorted(CASES))
@pytest.mark.limit(90)
def test_a_restart_value_sends_the_stop_rebuilds_and_waits_for_a_zero_command(ros, tmp_path, board):
    case = CASES[board]
    # one frame of each type: frames the board sends together give one state, once all are there
    cycle = cycle_of(board)
    side, node = started(board, tmp_path)
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        side.command.publish(case["moving"]())
        wait_for(lambda: any(moves(case, f) for f in side.frames(case["type"])), 5.0, "motion")
        mark = len(side.frames(case["type"]))

        assert side.set(state_topic=f"hw/{board}/{NEXT_STATE}").successful
        wait_for(lambda: side.dump_value("restarts") == "1", 5.0, "the restart")
        assert side.frames(case["type"])[mark] == case["stop"]
        assert side.dump_value("waiting_for_zero") == "yes"
        assert "restart: stopped, rebuilt" in side.dump().split("recent events")[1]
        assert "restart: board" in node.output()

        # the rebuilt node publishes on the new topic only
        before = len(side.messages(f"hw/{board}/{NEXT_STATE}"))
        old = len(side.messages(f"hw/{board}/state"))
        for frame in cycle:
            side.feed.publish(frame)
        wait_for(lambda: len(side.messages(f"hw/{board}/{NEXT_STATE}")) > before, 5.0, "new state")
        assert len(side.messages(f"hw/{board}/state")) == old

        # a command that moves is refused and answered with the stop
        mark = len(side.frames(case["type"]))
        side.command.publish(case["moving"]())
        wait_for(lambda: len(side.frames(case["type"])) > mark, 5.0, "the stop frame")
        settle(0.2)
        assert not any(moves(case, f) for f in sent_after_restart(side, mark))
        assert side.dump_value("waiting_for_zero") == "yes"
        assert "waiting for a zero command after a restart" in side.dump()

        # the zero command ends the wait; then commands pass as before
        side.command.publish(case["zero"]())
        wait_for(lambda: side.dump_value("waiting_for_zero") == "no", 5.0, "the zero command")
        assert "zero command received" in side.dump().split("recent events")[1]
        wait_for_ready(side, board)  # the verdict started again as not ready
        mark = len(side.frames(case["type"]))
        side.command.publish(case["moving"]())
        wait_for(
            lambda: any(moves(case, f) for f in sent_after_restart(side, mark)), 5.0, "motion again"
        )
        assert node.alive(), node.output()


@pytest.mark.limit(90)
def test_two_changes_inside_restart_delay_rebuild_once_with_one_stop(ros, tmp_path):
    case = CASES["fr"]
    side, node = started("fr", tmp_path)
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        side.command.publish(case["moving"]())
        wait_for(lambda: any(moves(case, f) for f in side.frames(case["type"])), 5.0, "motion")
        mark = len(side.frames(case["type"]))

        assert side.set(state_topic=f"hw/fr/{NEXT_STATE}").successful
        settle(0.05)
        assert side.set(rx_depth=20).successful
        wait_for(lambda: side.dump_value("restarts") == "1", 5.0, "the restart")
        settle(3 * DELAY)
        assert side.dump_value("restarts") == "1"
        stops = [f for f in sent_after_restart(side, mark) if f == case["stop"]]
        assert len(stops) == 1


@pytest.mark.limit(90)
def test_a_longer_restart_delay_set_live_holds_the_restart_back(ros, tmp_path):
    side, node = started("fr", tmp_path)
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        assert side.set(restart_delay=1.0).successful
        assert side.set(state_topic=f"hw/fr/{NEXT_STATE}").successful
        settle(0.6)
        assert side.dump_value("restarts") == "0"
        wait_for(lambda: side.dump_value("restarts") == "1", 5.0, "the restart")


@pytest.mark.limit(90)
def test_a_wrong_value_is_refused_with_its_reason_and_changes_nothing(ros, tmp_path):
    side, node = started("fr", tmp_path)
    with ros.running(side), node:
        wait_for(side.ready, 10.0, "the node")
        refused = {
            "diagnostics_rate": side.set(diagnostics_rate=NAN),
            "health_period": side.set(health_period=-1.0),
            "heartbeat.period": side.set(heartbeat__period=0.0),
            "heartbeat.timeout": side.set(heartbeat__timeout=-0.2),
            "restart_delay": side.set(restart_delay=0.0),
            "trace.direction": side.set(trace__direction="up"),
            "event_log_size": side.set(event_log_size=0),
            "node_id": side.set(node_id=300),
            "rx_depth": side.set(rx_depth=0),
            "rx_topic": side.set(rx_topic="can fr rx"),
            "accept_commands": side.set(accept_commands=5),
            "tx.motors.length": side.set(tx__motors__length=9),
            "speed_limit": side.set(speed_limit=1),
        }
        for name, result in refused.items():
            assert not result.successful, name
            assert name in result.reason, result.reason
        settle(3 * DELAY)
        assert side.dump_value("restarts") == "0"
        assert side.dump_value("node_id") == "1"
        assert node.alive(), node.output()
