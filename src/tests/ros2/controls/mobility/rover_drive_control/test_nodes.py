"""Safety states of the nodes: e-stop, stale and bad input, bad parameters."""

import json
import math
import time

import pytest
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.time import Time
from rover_drive_adapter.joints.joint_names import JOINTS, STEER_JOINTS
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_drive_adapter.messages.wheel_feedback_msg import WheelFeedbackMsg
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.odometry.pose_integrator import Pose
from rover_drive_control.odometry.wheel_odometry_node import WheelOdometryNode
from rover_drive_control.settings import PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_msgs.msg import WheelModuleState
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import Probe, wait_for
from std_msgs.msg import Bool, String

pytestmark = pytest.mark.ros


NAMES = {
    SwerveKinematicsNode: "swerve_kinematics",
    WheelControllerNode: "wheel_controller",
    WheelOdometryNode: "wheel_odometry",
}


def build(cls, **params):
    """A node with the package's files and names, and some values of its own."""
    overrides = [Parameter(k.replace("__", "."), value=v) for k, v in params.items()]
    args = PackageFiles().cli_args(NAMES[cls])
    return cls(cli_args=args, parameter_overrides=overrides)


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


@pytest.fixture
def swerve(ros):
    node = build(SwerveKinematicsNode)
    node.setpoint_pub = Sink()
    yield node
    node.destroy_node()


@pytest.fixture
def controller(ros):
    node = build(WheelControllerNode, auto_arm=True)
    node.effort.publisher = Sink()
    yield node
    node.destroy_node()


def command(vx):
    t = Twist()
    t.linear.x = vx
    return t


def wheel_speed(node):
    node.step()
    return node.setpoint_pub.msgs[-1].velocity[4]


def drive(node, vx, steps=20):
    out = 0.0
    for _ in range(steps):
        node.on_cmd(command(vx))
        out = wheel_speed(node)
    return out


def test_after_an_estop_release_the_rover_waits_for_a_new_command(swerve):
    assert drive(swerve, 0.5) > 0.1
    swerve.on_estop(True)
    assert drive(swerve, 0.5) == 0.0
    swerve.on_estop(False)
    assert drive(swerve, 0.5) == 0.0  # the old command is still being sent
    settled(swerve)
    drive(swerve, 0.0, 1)  # the sender lets go
    assert drive(swerve, 0.5) > 0.0


def test_a_zero_of_the_stop_still_on_its_way_does_not_end_the_wait(swerve):
    drive(swerve, 0.5)
    swerve.on_estop(True)
    swerve.on_estop(False)
    drive(swerve, 0.0, 1)  # sent by a teleop that had not heard the release yet
    assert drive(swerve, 0.5) == 0.0  # its stick is still held


def settled(node):
    """The release is older than release_settle."""
    gate = node.session.gate
    gate.released -= Duration(seconds=gate.settle + 0.1)


def silent(node):
    node.session.velocity.time = node.get_clock().now() - Duration(seconds=2)


def test_silence_right_after_a_release_is_not_a_new_command(swerve):
    drive(swerve, 0.5)
    swerve.on_estop(True)
    swerve.on_estop(False)
    silent(swerve)  # the mux passed nothing during the stop
    assert drive(swerve, 0.5) == 0.0


def test_a_sender_first_heard_long_after_the_release_waits_for_its_zero(swerve):
    swerve.on_estop(True)
    swerve.on_estop(False)
    swerve.session.gate.released -= Duration(seconds=3600)
    assert drive(swerve, 0.5) == 0.0
    drive(swerve, 0.0, 1)
    assert drive(swerve, 0.5) > 0.0


def test_a_release_that_was_never_engaged_holds_nothing(swerve):
    swerve.on_estop(False)
    assert drive(swerve, 0.5) > 0.0


def test_a_clock_that_jumps_back_makes_the_command_stale(swerve):
    drive(swerve, 0.5)
    swerve.session.velocity.time = swerve.get_clock().now() + Duration(seconds=100)
    for _ in range(200):
        speed = wheel_speed(swerve)
    assert speed == 0.0


def test_spot_mode_is_accepted(swerve):
    swerve.on_mode(String(data="spot"))
    assert swerve.solver.mode == "spot"


def feed(node, velocity=0.0, speed_setpoint=5.0):
    stamp = node.get_clock().now().to_msg()
    node.on_setpoints(
        JointStateMsg.make(
            stamp,
            JOINTS,
            position=[0.0] * 4 + [math.nan] * 4,
            velocity=[0.0] * 4 + [speed_setpoint] * 4,
        )
    )
    pos = {j: 0.0 for j in JOINTS[:4]}
    vel = {j: velocity for j in JOINTS}
    node.on_feedback(pos, vel, list(JOINTS), stamp)


def last_effort(node):
    node.step()
    return list(node.effort.publisher.msgs[-1].effort)


def test_the_controller_runs_with_fresh_input(controller):
    feed(controller)
    assert last_effort(controller)[4] > 0.0 and controller.state == "running"


def test_nan_feedback_stops_the_controller(controller):
    feed(controller)
    last_effort(controller)
    controller.inputs.feedback_time = {}
    stamp = controller.get_clock().now().to_msg()
    modules = [
        {"wheel": w, "flags": 3, "steer_position": math.nan, "drive_velocity": math.nan}
        for w in WHEELS
    ]
    pos, vel, present = WheelFeedbackMsg.to_dicts(WheelFeedbackMsg.make(stamp, 1, 1, modules))
    controller.on_feedback(pos, vel, present, stamp)
    assert last_effort(controller) == [0.0] * 8
    assert controller.state == "feedback_stale"


def test_a_clock_that_jumps_back_makes_the_feedback_stale(controller):
    feed(controller)
    later = controller.get_clock().now() + Duration(seconds=100)
    controller.inputs.feedback_time = dict.fromkeys(JOINTS, later)
    assert last_effort(controller) == [0.0] * 8 and controller.state == "feedback_stale"


def test_an_estop_brakes_a_turning_wheel(controller):
    feed(controller)
    controller.inputs.velocity.update({j: 2.0 for j in JOINTS if j.endswith("_drive")})
    controller.on_estop(True)
    effort = last_effort(controller)
    assert controller.state == "braking"
    assert all(u < 0.0 for u in effort[4:]), effort  # against the motion


def test_without_braking_an_estop_cuts_the_effort(controller):
    controller.machine.estop_brake = False
    feed(controller)
    controller.on_estop(True)
    assert last_effort(controller) == [0.0] * 8 and controller.state == "estop"


def test_there_is_no_braking_without_feedback_or_when_disarmed(controller):
    controller.on_estop(True)
    assert last_effort(controller) == [0.0] * 8 and controller.state == "estop"
    feed(controller)
    controller.armed = False
    assert last_effort(controller) == [0.0] * 8 and controller.state == "estop"
    controller.on_estop(False)
    assert last_effort(controller) == [0.0] * 8 and controller.state == "disarmed"


def test_the_shutdown_hook_leaves_no_effort(controller):
    controller.stop()
    assert list(controller.effort.publisher.msgs[-1].effort) == [0.0] * 8


@pytest.fixture
def remote(ros):
    node = build(WheelControllerNode, auto_arm=True, remote=True)
    node.effort.publisher, node.remote_output.publisher = Sink(), Sink()
    yield node
    node.destroy_node()


def enabled(node):
    node.step()
    return node.remote_output.publisher.msgs[-1].data


def test_a_remote_controller_enables_the_loops_only_while_they_may_run(remote):
    assert not enabled(remote) and remote.state == "feedback_stale"
    feed(remote)
    assert enabled(remote) and remote.state == "running"
    remote.armed = False
    assert not enabled(remote) and remote.state == "disarmed"
    assert remote.effort.publisher.msgs == []  # the loops elsewhere send the effort


def test_a_remote_controller_keeps_the_loops_on_while_braking(remote):
    feed(remote)
    remote.on_estop(True)
    assert enabled(remote) and remote.state == "braking"
    remote.on_estop(False)
    assert not enabled(remote) and remote.state == "running"  # dropped, the loops reset
    remote.remote_output.reset_until = None
    assert enabled(remote)


def test_a_remote_estop_cuts_the_loops_without_feedback_or_braking(remote):
    remote.on_estop(True)
    assert not enabled(remote) and remote.state == "estop"  # no feedback
    feed(remote)
    remote.machine.estop_brake = False
    assert not enabled(remote) and remote.state == "estop"
    remote.machine.estop_brake = True
    remote.armed = False
    assert not enabled(remote) and remote.state == "estop"  # disarmed


def test_a_remote_controller_cuts_the_loops_when_the_setpoints_go_stale(remote):
    feed(remote)
    assert enabled(remote)
    remote.inputs.setpoint_time = remote.get_clock().now() - Duration(seconds=2)
    assert not enabled(remote) and remote.state == "setpoints_stale"


def test_a_remote_controller_publishes_the_gains_and_disables_on_exit(remote):
    assert json.loads(remote.remote_output.config_msg.data) == remote.ctl.config()
    remote.stop()
    assert remote.remote_output.publisher.msgs[-1].data is False


@pytest.mark.parametrize("make", [SwerveKinematicsNode, WheelControllerNode])
def test_a_restarted_node_learns_that_the_estop_is_on(ros, make):
    sender = Probe("estop_sender")
    sender.create_publisher(Bool, "safety/estop", LATCHED).publish(Bool(data=True))
    with ros.running(sender):
        node = build(make)
        with ros.running(node):
            wait_for(lambda: node.estop, 10, "the e-stop")


@pytest.mark.parametrize("qos", [LATCHED, 10], ids=["sent_before_the_start", "live_only"])
def test_the_steer_mode_is_heard(ros, qos):
    sender = Probe("mode_sender")
    publisher = sender.create_publisher(String, "mobility/steer_mode", qos)
    with ros.running(sender):
        if qos == LATCHED:
            publisher.publish(String(data="spot"))  # before the node exists
        node = build(SwerveKinematicsNode)
        with ros.running(node):
            if qos != LATCHED:
                wait_for(lambda: publisher.get_subscription_count() > 0, 10, "the subscription")
                publisher.publish(String(data="spot"))
            wait_for(lambda: node.solver.mode == "spot", 10, "the steer mode")


@pytest.mark.parametrize(
    "make,name,value",
    [
        (SwerveKinematicsNode, "update_rate", 0.0),
        (SwerveKinematicsNode, "max_speed", math.nan),
        (SwerveKinematicsNode, "command_timeout", -1.0),
        (WheelControllerNode, "update_rate", 0.0),
        (WheelControllerNode, "diagnostics_rate", 0.0),
        (WheelControllerNode, "feedback_timeout", math.nan),
        (WheelControllerNode, "steer.kp", math.nan),
        (WheelControllerNode, "drive.kp", -1.0),
        (WheelControllerNode, "fl_drive.ki", math.inf),
        (WheelControllerNode, "steer.kpp", 1.0),
    ],
)
def test_bad_parameters_are_refused_by_name(ros, make, name, value):
    with pytest.raises(ValueError, match=name.replace(".", "\\.")):
        build(make, **{name: value}).destroy_node()


def test_a_bad_covariance_is_refused(ros):
    with pytest.raises(ValueError, match="twist_covariance"):
        build(WheelOdometryNode, twist_covariance=[0.1, math.nan, 0.1])


@pytest.mark.parametrize("name", ["steer.kp", "drive.ki", "feedback_timeout"])
def test_settings_read_at_start_cannot_be_changed_later(ros, name):
    node = build(WheelControllerNode, steer__kp=3.0)
    try:
        assert not node.set_parameters([Parameter(name, value=1.0)])[0].successful
    finally:
        node.destroy_node()


def test_the_steer_setpoint_rate_does_not_spike_when_the_seed_arrives(swerve):
    swerve.step()  # the solver has stepped from angle 0 before the first feedback
    swerve.on_feedback({j: 0.5 for j in STEER_JOINTS}, {}, set(), None)
    swerve.step()
    rates = swerve.setpoint_pub.msgs[-1].velocity[:4]
    assert rates == pytest.approx([0.0] * 4)


@pytest.mark.parametrize(
    "make,name",
    [
        (WheelControllerNode, "feedback_timeout"),
        (WheelControllerNode, "setpoint_timeout"),
    ],
)
def test_a_zero_timeout_is_refused_by_name(ros, make, name):
    with pytest.raises(ValueError, match=name):
        build(make, **{name: 0.0}).destroy_node()


def test_a_zero_command_timeout_still_means_off(ros):
    node = build(SwerveKinematicsNode, command_timeout=0.0)
    node.destroy_node()


def absurd_feedback(value):
    flags = WheelModuleState.STEER_VALID | WheelModuleState.DRIVE_VALID
    modules = [
        {"wheel": w, "flags": flags, "steer_position": 0.0, "drive_velocity": value} for w in WHEELS
    ]
    return WheelFeedbackMsg.make(Time().to_msg(), 1, 1, modules)


@pytest.mark.parametrize("bad", [1e308, -3.4e38, 1e30])
def test_absurd_wheel_feedback_does_not_move_the_odometry_pose(ros, bad):
    node = build(WheelOdometryNode)
    node.pub = Sink()
    try:
        for value in (0.0, bad, bad, 0.0, 0.0):
            pos, vel, present = WheelFeedbackMsg.to_dicts(absurd_feedback(value))
            node.on_feedback(pos, vel, present, Time().to_msg())
            time.sleep(0.01)
        assert node.odometry.pose == Pose()
    finally:
        node.destroy_node()


def test_absurd_setpoints_are_not_taken(controller):
    msg = JointStateMsg.make(Time().to_msg(), JOINTS, position=[1e308] * 8, velocity=[-1e308] * 8)
    controller.on_setpoints(msg)
    assert controller.inputs.setpoints == {} and controller.inputs.setpoint_rates == {}


@pytest.mark.parametrize("make", list(NAMES))
def test_a_node_without_its_files_stops_and_names_a_parameter(ros, make):
    with pytest.raises(ValueError, match="is not set"):
        make().destroy_node()
