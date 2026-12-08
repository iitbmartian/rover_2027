"""A silent or dead part of the drive stack stops the wheels and is reported."""

import pytest
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from rover_test_utils import wait_for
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

    def __init__(self, observer, expected, stack):
        self.settings = expected.stop
        self.timeout = expected.timeouts.startup
        self.fault = FaultInjector(stack)
        self._observer = observer
        observer.listen("/mobility/wheel_setpoints", JointState)
        observer.listen("/mobility/effort_cmd", JointState)
        observer.listen("/mobility/diagnostics", DiagnosticArray)
        drive = self.settings["drive"]
        command = TwistStamped()
        command.twist.linear.x = drive["speed"]
        self.commander = Commander(observer, TwistStamped, "/cmd_vel", command, drive["rate"])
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

    def state(self):
        msg = self._last("/mobility/diagnostics")
        found = [s.message for s in msg.status if s.name == "mobility/controller"] if msg else []
        return found[0] if found else None


@pytest.fixture
def drive(observer, expected, stack):
    running = Drive(observer, expected, stack)
    yield running
    running.fault.thaw()


def test_a_silent_commander_stops_the_wheels(drive):
    drive.commander.silence()
    wait_for(drive.stopped, drive.settings["deadline"], "zero wheel speed setpoints")


@pytest.mark.xfail(
    strict=True,
    reason="finding: swerve_kinematics zeroes a stale cmd_vel but no diagnostic reports it",
)
def test_a_silent_commander_is_reported(drive):
    drive.commander.silence()
    wait_for(lambda: drive.state() != "running", drive.settings["deadline"], "a diagnostic")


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


@pytest.mark.xfail(
    strict=True,
    reason="finding: estop_timeout is 0 in mobility.yaml, so a hung estop node goes unnoticed",
)
def test_a_hung_estop_node_stops_the_wheels(drive):
    drive.fault.freeze("estop")
    wait_for(drive.stopped, drive.settings["deadline"], "zero wheel speed setpoints")
