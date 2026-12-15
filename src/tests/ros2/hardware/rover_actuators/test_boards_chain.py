"""can.launch.py with the board nodes (and the ODrive actuator and sensor nodes) on vcan0 against
fake boards that behave as the firmware does: the wrist and the link base are heard, answered and
commanded through their board nodes."""

import signal
import time

import pytest
from can_system import CanSystem
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from firmware_boards import BASE, WRIST, FirmwareBoards, can_id, release_brake
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHealth, CanHealth, Stm32BoardCommand, Stm32BoardState
from rover_test_utils import Probe, wait_for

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
    probe.listen("hw/wrist/state", Stm32BoardState, 100)
    probe.listen("hw/base/state", Stm32BoardState, 200)
    probe.listen("diagnostics", DiagnosticArray, 100)
    probe.listen("can/can0/health", CanHealth, LATCHED)
    probe.listen("can/can1/health", CanHealth, LATCHED)  # the payload bus has its own manager


def latest(probe):
    return {s.name: s for m in probe.messages("diagnostics") for s in m.status}


STATUSES = ["wrist_board: wrist", "base_board: base"]


def duties(first, second):
    command = Stm32BoardCommand()
    command.motor1.duty, command.motor2.duty = first, second
    return command


@pytest.mark.limit(90)
def test_every_board_is_heard_answered_and_commanded(ros, boards):
    probe = Probe("boards_chain")
    listen(probe)
    release_brake(probe)  # the released state, as the brake node publishes it
    wrist = probe.create_publisher(Stm32BoardCommand, "hw/wrist/command", 10)
    base = probe.create_publisher(Stm32BoardCommand, "hw/base/command", 10)
    with ros.running(probe), CanSystem() as launch:
        # every board answers the heartbeat, with its own width of the sum
        def healthy():
            status = latest(probe)
            return all(n in status and status[n].level == DiagnosticStatus.OK for n in STATUSES)

        wait_for(healthy, 20.0, "every board ok in diagnostics")

        got = probe.wait_for_messages("hw/wrist/state")[-1]
        assert (got.motor1.angle, got.motor2.angle) == (0x1234, 65535)
        assert (got.motor1.current, got.motor2.current) == (4095, 513)
        got = probe.wait_for_messages("hw/base/state")[-1]
        assert (got.motor1.angle, got.motor2.angle, got.motor1.current) == (0xBEEF, 4999, 2748)
        boards.limit(1, 0)
        wait_for(
            lambda: probe.messages("hw/base/state")[-1].motor1.limit1 == 1, 10.0, "the limit frame"
        )
        assert probe.messages("hw/base/state")[-1].motor2.limit2 == 0

        # commands reach the bus as the boards read them: the board node encodes the duties it is
        # given, the zero lock and the signs are arm_boards'
        time.sleep(1.0)
        since = time.monotonic()
        wrist.publish(duties(1.0, -0.5))
        base.publish(duties(-1.0, 0.4))
        cases = [(WRIST, bytes([1, 255, 0, 128])), (BASE, bytes([0, 255, 1, 102]))]
        for node, command in cases:
            boards.wait_for_frame(can_id(node, 18), command, since)

        # a board that is switched off is reported
        boards.silent.add(WRIST)

        def wrist_is_gone():
            messages = probe.messages("can/can1/health", 1)  # the wrist is on the payload bus
            states = {b.name: b.state for b in messages[0].boards} if messages else {}
            return states.get("wrist") == BoardHealth.LOST

        wait_for(wrist_is_gone, 10.0, "a silent wrist")
        assert launch.alive(), launch.output()
        launch.stop(signal.SIGINT, 20.0)
