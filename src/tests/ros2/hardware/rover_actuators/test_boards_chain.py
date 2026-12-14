"""can.launch.py with actuators.launch.py and sensors.launch.py on vcan0 against fake boards that
behave as the firmware does."""

import signal
import time

import pytest
from can_system import CanSystem
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from firmware_boards import BASE, GRIPPER, WRIST, FirmwareBoards, can_id, release_brake
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import (
    BaseCommand,
    BaseReadings,
    BoardHealth,
    CanHealth,
    GripperCommand,
    GripperReadings,
    WheelBoardState,
    WristCommand,
    WristReadings,
)
from rover_test_utils import Probe, wait_for
from std_msgs.msg import Int8MultiArray
from wheel_common import NODES

# firmware_boards put the folder of the driver's tests on the path
from can_boards import require_bus  # isort: skip

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


@pytest.fixture
def boards():
    require_bus()
    fake = FirmwareBoards()
    yield fake
    fake.close()


def listen(probe):
    for w in NODES:
        probe.listen(f"hw/drive/{w}/wheel_state", WheelBoardState, 2000)
    probe.listen("wrist_readings", WristReadings, 100)
    probe.listen("base_readings", BaseReadings, 200)
    probe.listen("gripper_readings", GripperReadings, 200)
    probe.listen("ls_base", Int8MultiArray, 100)
    probe.listen("diagnostics", DiagnosticArray, 100)
    probe.listen("can/can0/health", CanHealth, LATCHED)
    probe.listen("can/can1/health", CanHealth, LATCHED)  # the payload bus has its own manager


def latest(probe):
    return {s.name: s for m in probe.messages("diagnostics") for s in m.status}


STATUSES = [
    f"{n}: {w}" for w in NODES for n in (f"{w}_sensor", f"{w}_actuator", "can_manager_can0")
]
STATUSES += [
    "wrist_sensor: wrist",
    "wrist_actuator: wrist",
    "base_sensor: base",
    "base_actuator: base",
    "gripper_sensor: gripper",
    "gripper_actuator: gripper",
]


@pytest.mark.limit(90)
def test_every_board_is_heard_answered_and_commanded(ros, boards):
    probe = Probe("boards_chain")
    listen(probe)
    release_brake(probe)  # the released state, as the brake node publishes it
    wrist = probe.create_publisher(WristCommand, "wrist_commands", 10)
    base = probe.create_publisher(BaseCommand, "base_commands", 10)
    gripper = probe.create_publisher(GripperCommand, "gripper_commands", 10)
    with ros.running(probe), CanSystem() as launch:
        # the gripper was started, so it streams
        wait_for(lambda: probe.count("gripper_readings") >= 5, 40.0, "gripper readings")
        assert boards.frames(can_id(GRIPPER, 20))

        # every board answers the heartbeat, with its own width of the sum
        def healthy():
            status = latest(probe)
            return all(n in status and status[n].level == DiagnosticStatus.OK for n in STATUSES)

        wait_for(healthy, 20.0, "every board ok in diagnostics")

        # every wheel board becomes ready, and its values arrive
        def ready():
            rows = [m for w in NODES for m in probe.messages(f"hw/drive/{w}/wheel_state")]
            return {m.wheel for m in rows if m.flags & WheelBoardState.READY} == set(NODES)

        wait_for(ready, 10.0, "every wheel board ready")
        got = probe.wait_for_messages("wrist_readings")[-1]
        assert (got.quad_1, got.quad_2, got.current_1, got.current_2) == (0x1234, 65535, 4095, 513)
        got = probe.wait_for_messages("base_readings")[-1]
        assert (got.quad_1, got.quad_2, got.current) == (0xBEEF, 4999, 2748)
        got = probe.wait_for_messages("gripper_readings")[-1]
        assert (got.quad_1, got.quad_2, got.current_1, got.current_2) == (0x34, 255, 0xBC, 1)
        boards.limit(1, 0)
        probe.wait_for_messages("ls_base")
        assert probe.data("ls_base")[-1] == [1, 0]

        # commands reach the bus as the boards read them. After the start each board waits for a
        # zero command (arm.yaml has no pause_as_zero), then the next one goes through.
        wrist.publish(WristCommand())
        base.publish(BaseCommand())
        gripper.publish(GripperCommand(motor=0.0, servo=0.5))
        time.sleep(1.0)
        since = time.monotonic()
        wrist.publish(WristCommand(vel_l=1.0, vel_r=-0.5))
        base.publish(BaseCommand(velocity=-1.0, velocity_2=0.4))
        gripper.publish(GripperCommand(motor=1.0, servo=-1.0))
        cases = [
            (WRIST, bytes([1, 255, 0, 128]), bytes(4)),
            (BASE, bytes([0, 255, 1, 102]), bytes(4)),
            (GRIPPER, bytes([255, 0, 0]), bytes([0, 0, 0])),  # the servo stays at its end
        ]
        for node, command, stop in cases:
            sent = boards.wait_for_frame(can_id(node, 18), command, since)
            # the commands stop: no PWM
            boards.wait_for_frame(can_id(node, 18), stop, sent)
        time.sleep(0.6)
        held = {d for _, d in boards.frames(can_id(GRIPPER, 18), time.monotonic() - 0.4)}
        assert held == {bytes([0, 0, 0])}  # the driver's safe frame never moved the servo

        # a board that is switched off is reported
        boards.silent.add(WRIST)

        def wrist_is_gone():
            messages = probe.messages("can/can1/health", 1)  # the wrist is on the payload bus
            states = {b.name: b.state for b in messages[0].boards} if messages else {}
            return states.get("wrist") in (BoardHealth.UNHEALTHY, BoardHealth.LOST)

        wait_for(wrist_is_gone, 10.0, "a silent wrist")
        assert launch.alive(), launch.output()
        launch.stop(signal.SIGINT, 20.0)
