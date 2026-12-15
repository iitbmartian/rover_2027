"""The heartbeat cases of support/board_cases/heartbeats.yaml against today's nodes: the requests
the driver sends, the verdicts of the manager on recorded request and reply frames with their
times, and the ready and status verdicts of the sensor nodes of the wheel and the ODrive. Skipped
where vcan0 does not exist."""

import threading
import time

import pytest
from board_case_book import case_file, frame_bytes
from board_case_nodes import can_frame, sensor_argv
from can_boards import Boards, can_id, require_bus
from configs_values import node_id
from firmware_boards import FirmwareBoards
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from rover_msgs.msg import BoardHealth, CanFrame, OdriveStatus, WheelBoardState
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from test_can_manager import argv as manager_command
from test_can_manager import running
from test_heartbeats import node_argv

pytestmark = pytest.mark.ros

CASES = case_file("heartbeats")
NODES = {"fr": 41, "wrist": 45, "base": 46, "elbow": 47}  # ids nothing else on vcan0 uses
STATES = {
    "healthy": BoardHealth.HEALTHY,
    "unhealthy": BoardHealth.UNHEALTHY,
    "lost": BoardHealth.LOST,
}


@pytest.fixture
def bus():
    require_bus()
    observer = Boards()
    yield observer
    observer.close()


def manager_argv(folder):
    values = {
        "channel": "vcan0",
        "devices": "[" + ",".join(NODES) + "]",
        "log_dir": str(folder),
        **{f"device__{name}__node_id": node for name, node in NODES.items()},
    }
    return manager_command(**values)


def replay(bus, node, frames, start):
    """Put the frames of a case on the bus at their times, from the time `start`."""
    for item in frames:
        wait = start + item["t"] - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        bus.send(can_id(node, item["type"]), frame_bytes(item["data"]))


def judged(board, expect):
    """Why the health of a board is not the expected one, empty when it is."""
    if board is None:
        return "no health yet"
    wrong = [
        board.state != STATES[expect["state"]] and f"state {board.state}",
        "reason_has" in expect and expect["reason_has"] not in board.reason and board.reason,
        "reason_lacks" in expect and expect["reason_lacks"] in board.reason and board.reason,
        "wrong_heartbeats" in expect
        and board.wrong_heartbeats != expect["wrong_heartbeats"]
        and f"{board.wrong_heartbeats} wrong replies",
        "wrong_min" in expect
        and board.wrong_heartbeats < expect["wrong_min"]
        and f"{board.wrong_heartbeats} wrong replies",
        "delay" in expect
        and not expect["delay"][0] <= board.heartbeat_delay <= expect["delay"][1]
        and f"delay {board.heartbeat_delay}",
    ]
    return ", ".join(w for w in wrong if w)


@pytest.mark.parametrize("case", CASES["manager"], ids=lambda c: c["id"])
@pytest.mark.limit(60)
def test_the_manager_judges_recorded_frames_as_the_book_says(ros, bus, tmp_path, case):
    name, node = case["board"], NODES[case["board"]]
    with running(ros, manager_argv(tmp_path)) as manager:
        start = time.monotonic() + 0.2
        sender = threading.Thread(target=replay, args=(bus, node, case["frames"], start))
        sender.start()
        try:
            wait_for(
                lambda: not judged(manager.board(name), case["expect"]),
                8.0,
                f"{case['id']}: {case['expect']}",
            )
        except AssertionError:
            raise AssertionError(
                f"{case['id']}: {judged(manager.board(name), case['expect'])}"
            ) from None
        finally:
            sender.join(timeout=5)


@pytest.mark.parametrize("case", CASES["driver"], ids=lambda c: c["board"])
@pytest.mark.limit(90)
def test_the_driver_sends_the_requests_of_the_book(ros, case):
    require_bus()
    boards = FirmwareBoards()
    probe = Probe()
    client = probe.create_client(GetState, "can_bus_can0/get_state")
    try:
        with ros.running(probe), NodeProcess(node_argv()) as node:

            def active():
                assert node.alive(), node.output()
                if not client.service_is_ready():
                    return False
                future = client.call_async(GetState.Request())
                wait_for(future.done, 5.0, "the lifecycle state")
                return future.result().current_state.id == State.PRIMARY_STATE_ACTIVE

            wait_for(active, 15.0, "can_bus to become active")
            since = time.monotonic()
            settle(1.0)
            ident = can_id(node_id(case["board"]), case["type"])
            rows = [(t, d) for t, i, d in list(boards.rows) if i == ident and t >= since]
            low, high = case["per_second"]
            assert low <= len(rows) <= high, len(rows)
            assert {len(d) for _, d in rows} == {case["length"]}
            assert all(max(d[:2]) <= case["value_max"] for _, d in rows)
    finally:
        boards.close()


class Reading(Probe):
    """The CAN driver's side of one sensor node, and a reader of what it publishes."""

    def __init__(self, board, topic, kind):
        super().__init__(f"{board}_heartbeat_probe")
        self.feed = self.create_publisher(CanFrame, f"can/{board}/rx", 100)
        self.topic = topic
        self.listen(topic, kind, 1000)

    def ready(self):
        return self.feed.get_subscription_count() and self.count_publishers(self.topic)


@pytest.mark.parametrize("case", CASES["sensor"], ids=lambda c: c["id"])
@pytest.mark.limit(60)
def test_the_wheel_node_judges_replies_as_the_book_says(ros, case):
    board = case["board"]
    probe = Reading(board, f"hw/drive/{board}/wheel_state", WheelBoardState)
    with ros.running(probe), NodeProcess(sensor_argv(board, config_hash=case["config_hash"])):
        wait_for(probe.ready, 20.0, "the sensor node")
        probe.call(GetParameters, f"/{board}_sensor/get_parameters", GetParameters.Request(), 10.0)
        start, problems = time.monotonic(), []
        for item in case["frames"]:
            settle(max(0.0, start + item["t"] - time.monotonic()))
            before = probe.count(probe.topic)
            probe.feed.publish(can_frame(node_id(board), item["type"], frame_bytes(item["data"])))
            if "flags" in item:
                wait_for(lambda b=before: probe.count(probe.topic) > b, 10.0, "a state")
                flags = probe.messages(probe.topic)[-1].flags
                if flags != item["flags"]:
                    problems.append(f"t={item['t']}: flags {flags}, expected {item['flags']}")
    assert not problems, "\n".join(problems)


@pytest.mark.parametrize("case", CASES["odrive"], ids=lambda c: c["id"])
@pytest.mark.limit(60)
def test_an_odrive_status_times_out_as_the_book_says(ros, case):
    board = case["board"]
    probe = Reading(board, f"hw/arm/{board}/odrive_status", OdriveStatus)
    with ros.running(probe), NodeProcess(sensor_argv(board)):
        wait_for(probe.ready, 20.0, "the sensor node")
        probe.call(GetParameters, f"/{board}_sensor/get_parameters", GetParameters.Request(), 10.0)
        probe.feed.publish(can_frame(node_id(board), 1, frame_bytes(case["heartbeat"])))
        first = probe.wait_for_messages(probe.topic, 1)[0]
        for key, want in case["first"].items():
            assert getattr(first, key) == want, key
        then = probe.wait_for_messages(probe.topic, 2, timeout=case["within"])[1]
        for key, want in case["then"].items():
            assert getattr(then, key) == want, key
        settle(1.2)
        assert probe.count(probe.topic) == 2  # once, not on every check
