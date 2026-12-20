"""A silent commander gets safe frames on the bus, and a hung driver is reported."""

import time

import pytest
from can_boards import can_id
from rover_msgs.msg import CanHealth, Stm32BoardCommand, Stm32MotorCommand
from rover_test_utils import wait_for
from rover_test_utils.system.fault import Commander, FaultInjector
from rover_test_utils.system.stack import LaunchedStack
from wheel_frames import motors

pytestmark = pytest.mark.rostest


@pytest.fixture
def stack(boards, expected):
    """A fresh stack for every fault."""
    with LaunchedStack(expected.launch) as launched:
        yield launched
        print(launched.output()[-6000:])


WHEELS = ("fr", "fl", "br", "bl")


class Drive:
    """hw/<w>/controls_command of every wheel, through its command mux, at full rate, watched as
    frames on the bus."""

    def __init__(self, observer, expected, boards):
        self.settings = expected.stop
        self._boards = boards
        duty = self.settings["duty"]
        self._commanders = [
            Commander(
                observer,
                Stm32BoardCommand,
                f"/hw/{w}/controls_command",
                Stm32BoardCommand(
                    motor1=Stm32MotorCommand(duty=0.0), motor2=Stm32MotorCommand(duty=duty)
                ),
                self.settings["rate"],
            )
            for w in WHEELS
        ]
        wait_for(
            lambda: self.sent(motors(round(duty * 1000))[:4], time.monotonic() - 0.5),
            expected.timeouts.startup,
            "the duty command on the bus",
        )

    def sent(self, data, since):
        """Every wheel got this drive and steer duty in its newest motors frame after `since`."""
        for node in self.settings["wheel_nodes"]:
            frames = self._boards.frames(can_id(node, self.settings["motors_type"]), since)
            if not frames or bytes(frames[-1][-1])[:4] != data:
                return False
        return True

    def silence(self):
        """Every wheel's commander stops."""
        for commander in self._commanders:
            commander.silence()


@pytest.fixture
def drive(observer, expected, boards, stack):
    return Drive(observer, expected, boards)


def test_a_silent_commander_gets_safe_frames(drive):
    drive.silence()
    silenced = time.monotonic()
    wait_for(
        lambda: drive.sent(bytes(4), silenced),
        drive.settings["deadline"],
        "zero motors frames to every wheel",
    )


def test_a_hung_driver_is_reported(observer, expected, stack):
    observer.listen("/can/can0/health", CanHealth)

    def driver_alive():
        last = observer.messages("/can/can0/health", last=1)
        return last and last[0].driver_alive

    wait_for(driver_alive, expected.timeouts.startup, "the driver to be reported alive")
    fault = FaultInjector(stack)
    fault.freeze("can_container")
    try:
        wait_for(
            lambda: not driver_alive(),
            expected.stop["deadline"],
            "can/can0/health to lose the driver",
        )
    finally:
        fault.thaw()
