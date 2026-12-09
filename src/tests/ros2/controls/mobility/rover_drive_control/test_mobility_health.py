"""mobility_health names the wheel that sends no data, tells it from commands that get no answer,
and tells both from a silent cmd_vel, with the real kinematics and controller and a fake adapter."""

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter
from rover_drive_control.health.mobility_health_node import MobilityHealthNode
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.settings import PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_drive_joints.messages.wheel_feedback_msg import WheelFeedbackMsg
from rover_msgs.msg import WheelFeedback, WheelModuleState
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import Probe, settle, wait_for
from sensor_msgs.msg import JointState
from test_nodes import build

pytestmark = pytest.mark.ros

BOTH = WheelModuleState.STEER_VALID | WheelModuleState.DRIVE_VALID
HEALTH = "mobility/health"


class FakeAdapter(Probe):
    """The adapter of a target: wheel feedback at 50 Hz for the wheels that are alive, and a
    record of the effort it receives. A test drops a wheel, or only its drive joint."""

    def __init__(self):
        super().__init__("fake_adapter")
        self.alive = set(WHEELS)
        self.drive_dead = set()
        self._seq = 0
        self._publisher = self.create_publisher(WheelFeedback, "mobility/wheel_feedback", 10)
        self.create_timer(0.02, self._send)
        self.listen("mobility/effort_cmd", JointState)
        self.listen(HEALTH, DiagnosticArray)

    def _send(self):
        self._seq += 1
        modules = [
            {
                "wheel": w,
                "flags": BOTH & ~(WheelModuleState.DRIVE_VALID if w in self.drive_dead else 0),
                # a value that is left out is NaN and the joint then never counts as fresh
                "steer_position": 0.0,
                "steer_velocity": 0.0,
                "drive_velocity": 0.0,
            }
            for w in WHEELS
            if w in self.alive
        ]
        stamp = self.get_clock().now().to_msg()
        self._publisher.publish(
            WheelFeedbackMsg.make(stamp, WheelFeedback.SOURCE_MOCK, self._seq, modules)
        )

    def array(self):
        """The newest mobility/health message, or None."""
        found = self.messages(HEALTH, last=1)
        return found[0] if found else None

    def top(self):
        """The status of the whole drive, or None."""
        array = self.array()
        return array.status[0] if array else None

    def wheel(self, wheel):
        """The values of one wheel's status as a dict, or None."""
        array = self.array()
        for status in array.status if array else []:
            if status.name == f"{HEALTH}/{wheel}":
                return {kv.key: kv.value for kv in status.values}
        return None


def make_health(**params):
    """The node with the package's files and names, and short timeouts so a test is quick."""
    values = {
        "publish_rate": 20.0,
        "rate_window": 1.0,
        "command_timeout": 0.2,
        "setpoint_timeout": 0.2,
        "cmd_vel_timeout": 0.3,
        **params,
    }
    overrides = [Parameter(name, value=value) for name, value in values.items()]
    return MobilityHealthNode(
        cli_args=PackageFiles().cli_args("mobility_health"), parameter_overrides=overrides
    )


@pytest.fixture
def rig(ros):
    """The kinematics, the controller and the health node, with a fake adapter and a cmd_vel
    that asks for motion, all spinning."""
    adapter = FakeAdapter()
    # no e-stop node runs here: with the watchdog on, the nodes count the e-stop as engaged
    nodes = [
        build(SwerveKinematicsNode, estop_timeout=0.0),
        build(WheelControllerNode, estop_timeout=0.0),
        make_health(),
    ]
    command = adapter.create_publisher(TwistStamped, "cmd_vel", 10)
    moving = TwistStamped()
    moving.twist.linear.x = 0.5
    timer = adapter.create_timer(0.05, lambda: command.publish(moving))
    with ros.running(adapter, *nodes):
        adapter.cmd_vel_timer = timer
        yield adapter


def test_health_takes_the_wheel_stale_limit_from_the_controller_file(ros):
    node = make_health()
    try:
        owned = PackageFiles().owned_value("wheel_controller", "feedback_timeout")
        assert node.health.limits.feedback_timeout == owned
        assert "feedback_timeout" not in node.get_parameters_by_prefix("")
    finally:
        node.destroy_node()


def say(adapter):
    """The reason of the whole drive now, for a failure message."""
    top = adapter.top()
    return top and (top.level, top.message)


def test_a_drive_whose_wheels_all_answer_is_ok_with_rates_and_ages(rig):
    # ok is also the level of "cmd_vel never heard", which the first reports say: wait for the words
    wait_for(
        lambda: rig.top() and rig.top().message == "all wheels send data and receive commands",
        10,
        "an ok drive",
    )
    assert rig.top().level == DiagnosticStatus.OK
    assert [s.name for s in rig.array().status] == [
        HEALTH,
        *(f"{HEALTH}/{w}" for w in WHEELS),
    ]
    fl = rig.wheel("fl")
    assert (fl["feedback_state"], fl["command_state"]) == ("ok", "ok")
    assert float(fl["feedback_rate"]) > 10.0 and float(fl["command_rate"]) > 10.0


def test_a_wheel_that_loses_its_feedback_is_named_and_the_others_stay_ok(rig):
    wait_for(lambda: rig.top() and rig.top().level == DiagnosticStatus.OK, 10, "an ok drive")
    rig.alive.discard("fl")
    wait_for(lambda: "wheel fl" in (rig.top().message), 10, f"wheel fl named, now {say(rig)}")
    assert rig.top().level == DiagnosticStatus.ERROR
    assert rig.top().message == "no data coming from wheel fl"
    assert rig.wheel("fl")["feedback_state"] == "stale"
    assert rig.wheel("fr")["feedback_state"] == "ok"
    rig.alive.add("fl")
    wait_for(lambda: rig.top().level == DiagnosticStatus.OK, 10, f"recovery, now {say(rig)}")
    assert rig.wheel("fl")["feedback_state"] == "ok"


def test_a_wheel_whose_drive_joint_is_dropped_is_missing_that_joint(rig):
    wait_for(lambda: rig.top() and rig.top().level == DiagnosticStatus.OK, 10, "an ok drive")
    rig.drive_dead.add("br")
    wait_for(lambda: "(drive)" in rig.top().message, 10, f"the drive joint named, now {say(rig)}")
    assert rig.top().message == "no data coming from wheel br (drive)"
    assert rig.wheel("br")["feedback_state"] == "missing"
    assert rig.wheel("br")["feedback_absent"] == "drive"


def test_effort_that_flows_to_an_adapter_that_answers_nothing_is_commands_not_reaching(rig):
    wait_for(lambda: rig.top() and rig.top().level == DiagnosticStatus.OK, 10, "an ok drive")
    rig.alive.clear()
    wait_for(
        lambda: rig.top().message.startswith("commands not reaching"),
        10,
        f"commands not reaching, now {say(rig)}",
    )
    assert rig.top().level == DiagnosticStatus.ERROR
    assert rig.count("mobility/effort_cmd") > 0  # the effort did reach the adapter
    assert rig.wheel("fl")["command_state"] == "ok"
    assert rig.wheel("fl")["feedback_state"] == "stale"


def test_a_cmd_vel_that_stops_while_asking_for_motion_is_a_warning_not_a_wheel_fault(rig):
    wait_for(lambda: rig.top() and rig.top().level == DiagnosticStatus.OK, 10, "an ok drive")
    rig.cmd_vel_timer.cancel()
    wait_for(lambda: rig.top().level == DiagnosticStatus.WARN, 10, f"a warning, now {say(rig)}")
    assert rig.top().message == "cmd_vel silent: it stopped while asking for motion"
    assert rig.wheel("fl")["feedback_state"] == "ok"
    settle(0.2)
    assert rig.top().level == DiagnosticStatus.WARN


def test_loops_that_run_remotely_send_no_effort_and_that_is_not_an_error(ros):
    adapter = FakeAdapter()
    nodes = [
        build(SwerveKinematicsNode, estop_timeout=0.0),
        build(WheelControllerNode, remote=True, estop_timeout=0.0),
        make_health(remote=True),
    ]
    command = adapter.create_publisher(TwistStamped, "cmd_vel", 10)
    moving = TwistStamped()
    moving.twist.linear.x = 0.5
    adapter.create_timer(0.05, lambda: command.publish(moving))
    with ros.running(adapter, *nodes):
        wait_for(lambda: adapter.top() and adapter.top().level == DiagnosticStatus.OK, 10, "ok")
        settle(1.0)  # longer than command_timeout: a missing effort would show by now
        assert adapter.top().level == DiagnosticStatus.OK, say(adapter)
        assert adapter.count("mobility/effort_cmd") == 0
        assert adapter.wheel("fl")["command_state"] == "remote"
