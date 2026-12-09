"""A silent or dead part of the drive stack stops the wheels and is reported."""

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from rover_test_utils import settle, wait_for
from rover_test_utils.estop import EstopRelease
from rover_test_utils.system.fault import Commander, FaultInjector
from rover_test_utils.system.stack import LaunchedStack
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.rostest


@pytest.fixture
def stack(expected):
    """A fresh stack for every fault."""
    with LaunchedStack(expected.launch) as launched:
        yield launched
        print(launched.output()[-6000:])


class Drive:
    """The stack driving forward, watched at its setpoints, efforts and diagnostics."""

    def __init__(self, observer, expected, stack, release=True):
        self.settings = expected.stop
        self.timeout = expected.timeouts.startup
        self.fault = FaultInjector(stack)
        self._observer = observer
        observer.listen("/mobility/wheel_setpoints", JointState)
        observer.listen("/mobility/effort_cmd", JointState)
        observer.listen("/mobility/diagnostics", DiagnosticArray)
        if release:
            EstopRelease(observer).wait(self.timeout)
        drive = self.settings["drive"]
        command = TwistStamped()
        command.twist.linear.x = drive["speed"]
        self.commander = Commander(observer, TwistStamped, "/cmd_vel", command, drive["rate"])
        if release:
            wait_for(self.moving, self.timeout, "the wheels to be commanded")
            wait_for(lambda: self.state() == "running", self.timeout, "the controller to run")

    def _last(self, topic):
        found = self._observer.messages(topic, last=1)
        return found[0] if found else None

    def wheel_speeds(self):
        msg = self._last("/mobility/wheel_setpoints")
        pairs = zip(msg.name, msg.velocity, strict=True) if msg else []
        return [abs(v) for n, v in pairs if n.endswith("_drive")]

    def moving(self):
        return max(self.wheel_speeds(), default=0.0) > self.settings["moving_wheel"]

    def stopped(self):
        speeds = self.wheel_speeds()
        return speeds and max(speeds) < self.settings["stopped_wheel"]

    def no_effort(self):
        msg = self._last("/mobility/effort_cmd")
        return msg and msg.effort and not any(msg.effort)

    def status(self, name):
        """The newest diagnostic status of this name, none yet: None."""
        for msg in reversed(self._observer.messages("/mobility/diagnostics")):
            for status in msg.status:
                if status.name == name:
                    return status
        return None

    def state(self):
        found = self.status("mobility/controller")
        return found.message if found else None


@pytest.fixture
def drive(observer, expected, stack):
    running = Drive(observer, expected, stack)
    yield running
    running.fault.thaw()


def test_a_silent_commander_stops_the_wheels(drive):
    drive.commander.silence()
    wait_for(drive.stopped, drive.settings["deadline"], "zero wheel speed setpoints")


def test_a_silent_commander_is_reported(drive):
    wait_for(lambda: drive.status("mobility/cmd_vel"), drive.timeout, "the first cmd_vel report")
    assert drive.status("mobility/cmd_vel").level == DiagnosticStatus.OK
    drive.commander.silence()
    wait_for(
        lambda: drive.status("mobility/cmd_vel").level == DiagnosticStatus.WARN,
        drive.settings["deadline"],
        "the silent cmd_vel warning",
    )


def test_dead_kinematics_brake_and_are_reported(drive):
    drive.fault.kill("swerve_kinematics")
    wait_for(
        lambda: drive.state() == "braking_stale",
        drive.settings["deadline"],
        "the braking_stale diagnostic",
    )


def test_dead_feedback_cuts_the_effort_and_is_reported(drive):
    drive.fault.kill("mock_adapter")
    wait_for(
        lambda: drive.state() == "feedback_stale" and drive.no_effort(),
        drive.settings["deadline"],
        "zero effort and the feedback_stale diagnostic",
    )


def test_a_hung_estop_node_stops_the_wheels(drive):
    drive.fault.freeze("estop")
    wait_for(drive.stopped, drive.settings["deadline"], "zero wheel speed setpoints")


def test_a_restarted_estop_node_stops_the_wheels_until_a_release(drive):
    drive.fault.kill("estop")
    wait_for(drive.stopped, drive.settings["deadline"], "zero wheel speed setpoints")
    settle(3.0)  # the new node is up and the command keeps coming
    assert drive.stopped()


def test_nothing_moves_before_a_release(observer, expected, stack):
    drive = Drive(observer, expected, stack, release=False)
    wait_for(lambda: drive.state() == "braking", drive.timeout, "a stopped controller")
    settle(3.0)
    assert drive.stopped()
