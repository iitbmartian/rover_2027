"""can_bus sends the boards' heartbeats by itself: no actuator node runs here, only can_bus and
fake boards that answer as the firmware does. Skipped where vcan0 does not exist."""

import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix
from can_boards import CHANNEL, require_bus
from configs_values import DRIVER, DRIVER_FILE, full, kind, node_args
from firmware_boards import BASE, GRIPPER, WHEELS, WRIST, FirmwareBoards, can_id
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rover_test_utils import NodeProcess, Probe, settle, wait_for

pytestmark = pytest.mark.ros

WHEEL_BEAT = 2  # type of the wheel class's heartbeat request
PERIOD = 0.1


def node_argv():
    executable = Path(get_package_prefix("rover_can_bus")) / "lib" / "rover_can_bus" / "can_bus"
    return [
        str(executable),
        "--ros-args",
        *node_args(DRIVER),
        "--params-file",
        str(full(DRIVER_FILE)),
        "-p",
        f"channel:={CHANNEL}",
    ]


@pytest.fixture
def boards():
    require_bus()
    fake = FirmwareBoards()
    yield fake
    fake.close()


def beats(boards, node, frame_type, since):
    return [t for t, i, _ in list(boards.rows) if i == can_id(node, frame_type) and t >= since]


def test_every_board_is_sent_heartbeats_but_the_gripper_only_while_it_streams(ros, boards):
    probe = Probe()
    client = probe.create_client(GetState, "can_bus_can0/get_state")
    with ros.running(probe), NodeProcess(node_argv()) as node:

        def active():
            assert node.alive(), f"the node exited\n{node.output()}"
            if not client.service_is_ready():
                return False
            future = client.call_async(GetState.Request())
            wait_for(future.done, 5.0, "the lifecycle state")
            return future.result().current_state.id == State.PRIMARY_STATE_ACTIVE

        wait_for(active, 15.0, "can_bus to become active")
        since = time.monotonic()
        settle(1.0)
        for wheel in WHEELS:
            times = beats(boards, wheel, WHEEL_BEAT, since)
            assert 6 <= len(times) <= 12, (wheel, len(times))
        for node_id, name in ((WRIST, "wrist"), (BASE, "base")):
            assert len(beats(boards, node_id, kind(name, "heartbeat"), since)) >= 6, name
        assert beats(boards, GRIPPER, kind("gripper", "heartbeat"), since) == []  # not streaming

        boards.started = True  # the gripper starts to stream
        since = time.monotonic()
        wait_for(
            lambda: len(beats(boards, GRIPPER, kind("gripper", "heartbeat"), since)) >= 3,
            5.0,
            "heartbeats to the gripper once it streams",
        )
        boards.started = False  # it stops: the heartbeats stop after the feedback timeout
        settle(1.0)
        since = time.monotonic()
        settle(0.5)
        assert beats(boards, GRIPPER, kind("gripper", "heartbeat"), since) == []
