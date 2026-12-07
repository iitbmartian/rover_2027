"""A silent commander gets safe frames on the bus, and a hung driver is reported."""

import time

import pytest
from can_boards import can_id
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rover_msgs.msg import CanHealth, DriveCommand
from rover_test_utils import wait_for
from rover_test_utils.system.fault import Commander, FaultInjector
from rover_test_utils.system.stack import LaunchedStack

pytestmark = pytest.mark.rostest


@pytest.fixture
def stack(boards, expected):
    """A fresh stack for every fault."""
    with LaunchedStack(expected.launch) as launched:
        yield launched
        print(launched.output()[-6000:])


class Drive:
    """drive_command at full rate, watched as frames on the bus."""

    def __init__(self, observer, expected, boards):
        self.settings = expected.stop
        self._boards = boards
        pwm = self.settings["pwm"]
        command = DriveCommand(
            drive_direction=[True] * 4,
            drive_pwm=[pwm] * 4,
            explicit_direction=[True] * 4,
            explicit_pwm=[0] * 4,
        )
        self.commander = Commander(
            observer, DriveCommand, "/drive_command", command, self.settings["rate"]
        )
        wait_for(
            lambda: self.sent(bytes([1, pwm]), time.monotonic() - 0.5),
            expected.timeouts.startup,
            "the drive command on the bus",
        )

    def sent(self, data, since):
        """Every wheel got these bytes as its newest drive frame after `since`."""
        for node in self.settings["wheel_nodes"]:
            frames = self._boards.frames(can_id(node, self.settings["drive_type"]), since)
            if not frames or bytes(frames[-1][-1]) != data:
                return False
        return True


@pytest.fixture
def drive(observer, expected, boards, stack):
    return Drive(observer, expected, boards)


def test_a_silent_commander_gets_safe_frames(drive):
    drive.commander.silence()
    silenced = time.monotonic()
    wait_for(
        lambda: drive.sent(bytes(2), silenced),
        drive.settings["deadline"],
        "zero drive frames to every wheel",
    )


def test_a_hung_driver_is_reported(observer, expected, stack):
    observer.listen("/can/health", CanHealth)

    def driver_alive():
        last = observer.messages("/can/health", last=1)
        return last and last[0].driver_alive

    wait_for(driver_alive, expected.timeouts.startup, "the driver to be reported alive")
    fault = FaultInjector(stack)
    fault.freeze("can_container")
    try:
        wait_for(
            lambda: not driver_alive(), expected.stop["deadline"], "can/health to lose the driver"
        )
    finally:
        fault.thaw()


@pytest.mark.xfail(
    strict=True,
    reason="finding: neither can_bus nor wheel_actuator reports that drive_command stopped",
)
def test_a_silent_commander_is_reported(drive, observer):
    observer.listen("/diagnostics", DiagnosticArray)
    drive.commander.silence()

    def reported():
        return any(
            status.level != DiagnosticStatus.OK
            for msg in observer.messages("/diagnostics")
            for status in msg.status
            if status.name.startswith("wheel_actuator: ")
        )

    wait_for(reported, drive.settings["deadline"], "a wheel_actuator warning")
