"""The heartbeat cases of support/board_cases/heartbeats.yaml against the board nodes of
rover_can_boards: what a node asks and how often (on vcan0, through the CAN driver and the fake
firmware of the boards), and its verdicts on the replies of the book (a fake driver on the rx and
tx topics). The driver cases skip where vcan0 does not exist."""

import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix
from board_case_book import case_file, frame_bytes
from board_case_nodes import can_frame
from board_node_files import board_argv, board_parameters
from can_boards import can_id, require_bus
from configs_values import CONFIG, DRIVER, DRIVER_FILE, full, node_args, node_id
from firmware_boards import FirmwareBoards
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHeartbeat, CanFrame
from rover_test_utils import NodeProcess, Probe, settle, wait_for

pytestmark = pytest.mark.ros

CASES = case_file("heartbeats")
LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
# what each manager case of the book does to the board node's requests: the reply the fake board
# sends (a request without reply is "none"), and the reason the node gives where the book's differs
MODES = {
    "right_replies_turn_healthy": "right",
    "wrong_sum": "wrong",
    "reply_late_by_one_request_is_right": "late1",
    "reply_late_by_two_requests_is_wrong": "late2",
    "no_reply_while_requests_go_out": "none",
    "wrist_right_replies": "right",
    "base_sum_wraps_in_one_byte": "right",
}
# the book's replies carry protocol 0 and no hash: these cases judge the sum and the delay only
READY = {"ready.conditions": ["fresh_start"]}
REASONS = {"no_reply_while_requests_go_out": "no heartbeat reply yet"}


def ready_of(board):
    """READY for a board whose class has the fresh_start rule, none for a class without rules."""
    return READY if "ready.fresh_start.reason" in board_parameters(board) else {}


class FakeBusSide(Probe):
    """The CAN driver's side of one board node: answers its requests on the topics, as the board
    does in `mode`, and keeps the newest health."""

    def __init__(self, board, mode="right"):
        super().__init__(f"{board}_fake_driver")
        self.board, self.mode = board, mode
        self.layout = CONFIG.can_class(CONFIG.node(board).class_name)
        self.requests = []
        self.feed = self.create_publisher(CanFrame, f"can/{board}/rx", 100)
        self.create_subscription(CanFrame, f"can/{board}/tx", self._on_request, 100)
        self.listen(f"hw/{board}/health", BoardHeartbeat, LATCHED)
        self.sent = []

    def _on_request(self, frame):
        total = int(frame.data[0]) + int(frame.data[1])  # numpy uint8 would wrap at 256
        self.sent.append((time.monotonic(), bytes(frame.data[: frame.length])))
        self.requests.append(total)
        late = {"right": 0, "wrong": 0, "late1": 1, "late2": 2}.get(self.mode)
        if late is not None and len(self.requests) > late:
            self.reply(self.requests[-1 - late] + (1 if self.mode == "wrong" else 0))

    def reply(self, total, **values):
        """A reply that says `total`, with the other fields as the board has them at its start."""
        reply = self.layout.frame(self.layout.heartbeat)
        sum_field = next(f for f in reply.fields if f.name == "sum")
        total %= sum_field.raw_range[1] + 1  # the board's sum wraps in its field
        fields = {f.name: 0 for f in reply.fields} | {"sum": total} | values
        data = reply.encode(**fields)
        self.feed.publish(can_frame(node_id(self.board), reply.type, data))

    def health(self):
        found = self.messages(f"hw/{self.board}/health")
        return found[-1] if found else None


def judged(health, expect):
    """Why a health message is not what the book expects, empty when it is."""
    if health is None:
        return "no health yet"
    wrong = [
        health.ready != (expect["state"] == "healthy") and f"ready {health.ready}",
        "reason" in expect and expect["reason"] not in health.reason and health.reason,
        "wrong_heartbeats" in expect
        and health.wrong_replies != expect["wrong_heartbeats"]
        and f"{health.wrong_replies} wrong replies",
        "wrong_min" in expect
        and health.wrong_replies < expect["wrong_min"]
        and f"{health.wrong_replies} wrong replies",
        "delay" in expect
        and not expect["delay"][0] <= health.heartbeat_delay <= expect["delay"][1]
        and f"delay {health.heartbeat_delay}",
    ]
    return ", ".join(w for w in wrong if w)


@pytest.mark.parametrize(
    "case", [c for c in CASES["manager"] if c["id"] in MODES], ids=lambda c: c["id"]
)
@pytest.mark.limit(60)
def test_the_node_judges_the_replies_as_the_book_says(ros, tmp_path, case):
    board = case["board"]
    expect = dict(case["expect"])
    if case["id"] in REASONS:
        expect["reason"] = REASONS[case["id"]]
    elif expect["state"] == "unhealthy":
        expect["reason"] = expect.pop("reason_has")
    if "delay" in expect:  # the node takes the times itself, with the latency of the topics
        low, high = expect["delay"]
        expect["delay"] = [low - 0.02, high + 0.05]
    driver = FakeBusSide(board, MODES[case["id"]])
    with ros.running(driver):
        with NodeProcess(board_argv(board, tmp_path, **ready_of(board))) as node:
            try:
                wait_for(lambda: not judged(driver.health(), expect), 10.0, f"{case['id']}")
            except AssertionError:
                assert node.alive(), node.output()
                raise AssertionError(f"{case['id']}: {judged(driver.health(), expect)}") from None


@pytest.mark.parametrize("case", CASES["sensor"], ids=lambda c: c["id"])
@pytest.mark.limit(60)
def test_the_node_is_ready_and_not_ready_as_the_book_says(ros, tmp_path, case):
    board = case["board"]
    problems = []
    driver = FakeBusSide(board, "none")
    with ros.running(driver):
        with NodeProcess(
            board_argv(board, tmp_path, **{"ready.configuration.equals": case["config_hash"]})
        ) as node:
            wait_for(lambda: driver.requests, 10.0, "the first request")
            start = time.monotonic()
            for item in case["frames"]:
                settle(max(0.0, start + item["t"] - time.monotonic()))
                if item["type"] == 6:  # a reply of the book, with the sum of the newest request
                    data = bytearray(frame_bytes(item["data"]))
                    data[:2] = driver.requests[-1].to_bytes(2, "little")
                    driver.feed.publish(can_frame(node_id(board), 6, bytes(data)))
                if "flags" in item:
                    settle(0.05)
                    health = driver.health()
                    if health.ready != bool(item["flags"]):
                        problems.append(f"t={item['t']}: ready {health.ready}: {health.reason}")
            assert node.alive(), node.output()
    assert not problems, "\n".join(problems)


@pytest.mark.limit(60)
def test_an_odrive_heartbeat_keeps_the_axis_ready_for_a_while_and_no_request_goes_out(
    ros, tmp_path
):
    case = CASES["odrive"][0]
    board = case["board"]
    driver = FakeBusSide(board, "none")
    with ros.running(driver):
        with NodeProcess(board_argv(board, tmp_path)):
            wait_for(lambda: driver.health() is not None, 10.0, "the first health")
            assert not driver.health().ready
            for _ in range(3):
                driver.feed.publish(can_frame(node_id(board), 1, frame_bytes(case["heartbeat"])))
                settle(0.1)
            wait_for(lambda: driver.health().ready, 5.0, "ready after heartbeats")
            wait_for(lambda: not driver.health().ready, 5.0, "not ready after silence")
            assert "no heartbeat for more than" in driver.health().reason
            assert not driver.sent  # an ODrive sends its heartbeat unasked


@pytest.fixture
def firmware():
    require_bus()
    boards = FirmwareBoards()
    yield boards
    boards.close()


def driver_argv():
    executable = Path(get_package_prefix("rover_can_bus")) / "lib" / "rover_can_bus" / "can_bus"
    return [
        str(executable),
        "--ros-args",
        *node_args(DRIVER),
        "--params-file",
        str(full(DRIVER_FILE)),
        "-p",
        "channel:=vcan0",
    ]


@pytest.mark.parametrize("case", CASES["driver"], ids=lambda c: c["board"])
@pytest.mark.limit(90)
def test_the_node_sends_the_requests_of_the_book_over_the_bus(ros, firmware, tmp_path, case):
    probe = Probe()
    client = probe.create_client(GetState, "can_bus_can0/get_state")
    with (
        ros.running(probe),
        NodeProcess(driver_argv()) as driver,
        NodeProcess(board_argv(case["board"], tmp_path)),
    ):

        def active():
            assert driver.alive(), driver.output()
            if not client.service_is_ready():
                return False
            future = client.call_async(GetState.Request())
            wait_for(future.done, 5.0, "the lifecycle state")
            return future.result().current_state.id == State.PRIMARY_STATE_ACTIVE

        wait_for(active, 15.0, "can_bus to become active")
        ident = can_id(node_id(case["board"]), case["type"])
        since = time.monotonic()
        # the first request comes some time after the lifecycle state: count one second from it
        wait_for(
            lambda: any(i == ident and t >= since for t, i, _ in list(firmware.rows)),
            10.0,
            "the first request",
        )
        since = next(t for t, i, _ in list(firmware.rows) if i == ident and t >= since)
        settle(1.0)
        rows = [
            (t, d) for t, i, d in list(firmware.rows) if i == ident and since <= t < since + 1.0
        ]
        low, high = case["per_second"]
        assert low <= len(rows) <= high, len(rows)
        assert {len(d) for _, d in rows} == {case["length"]}
        assert all(max(d[:2]) <= case["value_max"] for _, d in rows)
