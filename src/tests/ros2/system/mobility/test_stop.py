"""A silent or dead part of the drive stack stops the wheels and is reported. The brake node is
the exception: only a person engages the brake, so a dead or frozen one stops nothing."""

import time

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from rover_test_utils import settle, wait_for
from rover_test_utils.brake import BrakeRelease
from rover_test_utils.system.fault import Commander, FaultInjector
from rover_test_utils.system.stack import LaunchedStack
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

pytestmark = pytest.mark.rostest

WHEELS = ("bl", "br", "fl", "fr")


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
            BrakeRelease(observer).wait(self.timeout)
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
        """The controller state. Its status names the state first, as "feedback_stale; fl: no
        feedback for 0.4 s". A running drive says "running", or only names its stale wheels."""
        found = self.status("mobility/controller")
        if not found:
            return None
        first = found.message.split(";")[0]
        return "running" if ":" in first else first

    def stale_wheels(self):
        """The wheels the controller status names as stale, sorted, as ["fl", "fr"]."""
        found = self.status("mobility/controller")
        values = {item.key: item.value for item in found.values} if found else {}
        text = values.get("stale_wheels", "")
        return sorted(part.split(":")[0] for part in text.split(", ")) if text else []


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
    """Feedback is judged per wheel. With the adapter dead every wheel is stale: each gets zero
    effort and is named in the warning, and only then is the state feedback_stale."""
    drive.fault.kill("mock_adapter")

    def reported():
        top = drive.status("mobility/controller")
        warned = top is not None and top.level == DiagnosticStatus.WARN
        named = drive.stale_wheels() == list(WHEELS)
        return warned and named and drive.state() == "feedback_stale" and drive.no_effort()

    wait_for(
        reported,
        drive.settings["deadline"],
        "zero effort and a feedback_stale warning that names every wheel",
    )


def keeps_moving(drive, seconds):
    """The wheels stay commanded for these seconds, checked every 0.1 s."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        assert drive.moving(), "the wheels stopped"
        settle(0.1)


def test_a_hung_brake_node_does_not_stop_the_wheels(drive):
    """Only a person engages the brake: a silent brake node engages nothing."""
    drive.fault.freeze("brake")
    keeps_moving(drive, drive.settings["deadline"])
    assert drive.state() == "running"


def test_a_dead_brake_node_does_not_stop_the_wheels(drive):
    """The drive keeps the last state through the respawn, and the new node starts released."""
    drive.fault.kill("brake")
    keeps_moving(drive, drive.settings["deadline"])
    assert drive.state() == "running"


def test_nothing_moves_while_the_stop_is_on(observer, expected, stack):
    """The brake starts released, so the test asks for the stop first."""
    request = SetBool.Request(data=True)
    answer = observer.call(SetBool, "/safety/brake_request", request, expected.timeouts.startup)
    assert answer.success, answer.message
    drive = Drive(observer, expected, stack, release=False)
    wait_for(lambda: drive.state() == "braking", drive.timeout, "a stopped controller")
    settle(3.0)
    assert drive.stopped()
