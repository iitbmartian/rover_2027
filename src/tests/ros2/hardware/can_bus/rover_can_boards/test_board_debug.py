"""The debugging tools of a board node: the dump service answers with the node's state as text, and
the frame trace is set while the node runs and logs under the rx and tx child loggers."""

import pytest
from board_case_book import BoardCaseBook
from board_case_nodes import can_frame
from board_node_files import board_argv
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHeartbeat, CanFrame
from rover_test_utils import NodeProcess, Probe, wait_for
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

BOARD = "fr"
NODE = f"{BOARD}_board"
LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class DebugSide(Probe):
    """The CAN driver's side of the node, and the caller of its dump and parameter services."""

    def __init__(self):
        super().__init__("board_debug_probe")
        self.feed = self.create_publisher(CanFrame, f"can/{BOARD}/rx", 100)
        self.brake = self.create_publisher(Bool, "safety/brake", LATCHED)
        self.listen(f"hw/{BOARD}/health", BoardHeartbeat, LATCHED)

    def dump(self):
        answer = self.call(Trigger, f"{NODE}/dump", Trigger.Request())
        assert answer.success
        return answer.message

    def set(self, name, **value):
        kinds = {
            "string_value": ParameterType.PARAMETER_STRING,
            "double_value": ParameterType.PARAMETER_DOUBLE,
            "integer_value": ParameterType.PARAMETER_INTEGER,
        }
        (key,) = value
        item = Parameter(name=name, value=ParameterValue(type=kinds[key], **value))
        request = SetParameters.Request(parameters=[item])
        return self.call(SetParameters, f"{NODE}/set_parameters", request).results[0]


def started(ros, tmp_path):
    side = DebugSide()
    node = NodeProcess(board_argv(BOARD, tmp_path))
    return side, node


@pytest.mark.limit(60)
def test_the_dump_answers_with_the_settings_the_verdict_the_counters_and_the_events(ros, tmp_path):
    side, node = started(ros, tmp_path)
    with ros.running(side), node:
        wait_for(lambda: bool(side.messages(f"hw/{BOARD}/health")), 10.0, "the node")
        text = side.dump()
        assert text.startswith(f"{NODE} (stm32), board {BOARD}\n")
        for part in ("settings:", "heartbeat:", "counters:", "brake:", "last refusals:"):
            assert part in text
        assert "  dump_service fr_board/dump\n" in text
        assert "  trace.direction none\n" in text
        assert "  verdict not ready: " in text
        assert "heartbeat not ready" in text.split("recent events")[1]
        side.brake.publish(Bool(data=True))
        wait_for(lambda: "  engaged yes\n" in side.dump(), 5.0, "the brake in the dump")
        assert "brake engaged" in side.dump().split("recent events")[1]


@pytest.mark.limit(60)
def test_the_trace_is_set_while_the_node_runs_and_logs_under_the_rx_and_tx_loggers(ros, tmp_path):
    book = BoardCaseBook.of(BOARD)
    case = next(c for c in book.rx if c.expect)
    side, node = started(ros, tmp_path)
    with ros.running(side), node:
        wait_for(lambda: bool(side.messages(f"hw/{BOARD}/health")), 10.0, "the node")
        assert f"{NODE}.rx]" not in node.output()
        assert side.set("trace.throttle", double_value=0.0).successful
        assert side.set("trace.direction", string_value="both").successful

        def traced():
            side.feed.publish(can_frame(book.node_id, case.type, case.data, case.stamp))
            output = node.output()
            return f"{NODE}.rx]: {BOARD} rx " in output and f"{NODE}.tx]: {BOARD} tx " in output

        wait_for(traced, 10.0, "trace lines on the rx and tx loggers")
        assert "  trace.direction both\n" in side.dump()
        assert side.set("trace.direction", string_value="none").successful


@pytest.mark.limit(60)
def test_a_wrong_trace_setting_and_a_wrong_value_of_another_parameter_are_refused(ros, tmp_path):
    side, node = started(ros, tmp_path)
    with ros.running(side), node:
        wait_for(lambda: bool(side.messages(f"hw/{BOARD}/health")), 10.0, "the node")
        wrong = side.set("trace.direction", string_value="up")
        assert not wrong.successful and "trace.direction" in wrong.reason
        negative = side.set("trace.throttle", double_value=-1.0)
        assert not negative.successful and "trace.throttle" in negative.reason
        negative_period = side.set("health_period", double_value=-1.0)
        assert not negative_period.successful and "health_period" in negative_period.reason
        unknown = side.set("brake_depth", integer_value=1)
        assert not unknown.successful
        assert side.set("health_period", double_value=1.0).successful
        assert side.set("event_log_size", integer_value=5).successful
