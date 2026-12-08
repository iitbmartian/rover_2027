"""can_hardware.launch.py between fake wheel boards on vcan0 and ROS topics."""

import signal
import time

import pytest
from firmware_boards import FirmwareBoards, can_id
from rover_msgs.msg import WheelBoardState, WheelLimitEvent
from rover_test_utils import NodeProcess, Probe, wait_for
from sensor_msgs.msg import JointState
from wheel_common import MOTORS, NODES, command, motors

# firmware_boards put the folder of the driver's tests on the path
from can_boards import require_bus  # isort: skip

pytestmark = pytest.mark.ros

LAUNCH = ["ros2", "launch", "rover_bringup", "can_hardware.launch.py", "channel:=vcan0"]


@pytest.fixture
def boards():
    require_bus()
    fake = FirmwareBoards()
    yield fake
    fake.close()


@pytest.mark.limit(90)
def test_duty_reaches_the_boards_and_their_state_comes_back(ros, boards):
    probe = Probe("wheel_chain")
    probe.listen("hw/drive/wheel_state", WheelBoardState, 2000)
    probe.listen("hw/drive/limit", WheelLimitEvent, 100)
    duty = probe.create_publisher(JointState, "hw/drive/duty", 1)
    with ros.running(probe), NodeProcess(LAUNCH) as launch:

        def ready():
            rows = probe.messages("hw/drive/wheel_state")
            return {m.wheel for m in rows if m.flags & WheelBoardState.READY} == set(NODES)

        wait_for(ready, 40.0, "every wheel board ready")
        since = time.monotonic()
        probe.create_timer(0.02, lambda: duty.publish(command(steer=(1.0, 0.0, 0.0, 0.0))))

        def sent():
            frames = boards.frames(can_id(NODES["fr"], MOTORS), since)
            return any(d[:4] == motors(100, 1000)[:4] for _, d in frames)

        wait_for(sent, 10.0, "the duty on the bus")
        # fr steers into its left switch: the board reports it and blocks that way
        wait_for(
            lambda: any(m.wheel == "fr" and m.left for m in probe.messages("hw/drive/limit")),
            20.0,
            "the left limit switch of fr",
        )
        assert launch.alive(), launch.output()
        launch.stop(signal.SIGINT, 20.0)
