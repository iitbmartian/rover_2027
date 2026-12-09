"""can_hardware.launch.py between fake wheel boards on vcan0 and ROS topics."""

import signal
import struct
import time

import pytest
from firmware_boards import FirmwareBoards, can_id, release_estop
from rover_msgs.msg import WheelBoardState, WheelLimitEvent
from rover_test_utils import NodeProcess, Probe, wait_for
from sensor_msgs.msg import JointState
from wheel_common import HEARTBEAT, MOTORS, NODES, command, motors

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
    release_estop(
        probe
    )  # the wheel node hears no e-stop (wheels.yaml); the arm nodes of the launch do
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


@pytest.mark.limit(120)
def test_a_restarted_wheel_board_is_sent_the_newest_duty_and_nothing_old(ros, boards):
    """fr is off for 1.5 s (more than silent_after) while duty 0.1 streams, then starts again with
    its motors at zero and the duty is 0.2 from that moment. What was sent before the return
    stays away from it. The motors frames of fr after the return are zero until the first 0.2
    (the safe frame of the driver, as the board starts). Every one after that carries 0.2."""
    probe = Probe("wheel_restart")
    level = [0.1]
    duty = probe.create_publisher(JointState, "hw/drive/duty", 1)
    release_estop(
        probe
    )  # the wheel node hears no e-stop (wheels.yaml); the arm nodes of the launch do
    fr = NODES["fr"]
    ident = can_id(fr, MOTORS)

    def raw_drives(since):
        return [struct.unpack("<hhB", bytes(d))[0] for _, d in boards.frames(ident, since)]

    with ros.running(probe), NodeProcess(LAUNCH) as launch:
        wait_for(lambda: boards.frames(can_id(fr, HEARTBEAT)), 40.0, "the first heartbeat of fr")
        probe.create_timer(0.01, lambda: duty.publish(command(drive=(level[0], 0.0, 0.0, 0.0))))
        wait_for(lambda: 100 in raw_drives(0.0), 20.0, "duty 0.1 on the bus")
        boards.power_off(fr)
        time.sleep(1.5)
        level[0] = 0.2
        returned = time.monotonic()
        boards.power_on(fr)
        wait_for(lambda: 200 in raw_drives(returned), 20.0, "duty 0.2 sent to fr again")
        time.sleep(0.5)
        drives = raw_drives(returned)
        first = drives.index(200)
        assert set(drives[:first]) <= {0}, drives[:20]
        assert set(drives[first:]) == {200}, drives[first : first + 20]
        assert boards.wheels[fr].duty[0] == pytest.approx(0.2)
        assert launch.alive(), launch.output()
        launch.stop(signal.SIGINT, 20.0)
