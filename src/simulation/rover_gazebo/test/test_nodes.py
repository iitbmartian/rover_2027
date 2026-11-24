"""The simulator nodes, run as real node classes against fake neighbours.

The nodes run in a background executor. Fake publishers feed them and a fake controller manager
answers the one service the kinematics node waits for. No simulator, no hardware.
Covers normal behavior and the failure cases: a non-finite command or joint sample must never become
a full speed or a full torque, the wheels must stop when the node exits, a bad rate must say so.
"""

import signal
import sys

import pytest
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rover_gazebo import (
    control_node,
    rocker_coupling_node,
    rocker_hold_node,
    rover_kinematics_node,
)
from rover_gazebo.geometry import ROCKER_ORDER, STEER_JOINTS, WHEEL_JOINTS
from rover_gazebo.qos import MODE_QOS
from rover_gazebo.teleop_common import MODE_KEYS, TeleopCore
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, settle, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String

pytestmark = pytest.mark.ros

NAN = float("nan")


# ------------------------------------------------------------------ helpers
def drive_probe(vx=0.0, vy=0.0, wz=0.0):
    """A probe that publishes a stamped cmd_vel at 20 Hz from a mutable dict."""
    cmd = {"vx": vx, "vy": vy, "wz": wz, "on": True}
    p = Probe()

    def msg():
        m = TwistStamped()
        m.header.stamp = p.get_clock().now().to_msg()
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = cmd["vx"], cmd["vy"], cmd["wz"]
        return m

    pub = p.create_publisher(TwistStamped, "cmd_vel", 10)
    p.create_timer(0.05, lambda: pub.publish(msg()) if cmd["on"] else None)
    p.listen("steer_controller/commands", Float64MultiArray)
    p.listen("wheel_controller/commands", Float64MultiArray)
    p.mode_pub = p.create_publisher(String, "rover/steer_mode", MODE_QOS)
    return p, cmd


def peak(rows):
    return max((abs(v) for row in rows for v in row), default=0.0)


# ------------------------------------------------------------------ kinematics node
def test_finite_forward_command_gives_expected_wheel_speed(ros):
    # control case: 0.5 m/s over a 0.14985 m wheel radius is about 3.34 rad/s
    p, cmd = drive_probe(vx=0.5)
    node = rover_kinematics_node.RoverKinematicsNode()
    with ros.running(node, p):
        settle(3.0)
        speeds = p.data("wheel_controller/commands", last=10)
    assert speeds
    assert peak(speeds) == pytest.approx(0.5 / 0.14985, rel=0.05)


def test_silence_stops_the_rover(ros):
    # control case: the 0.5 s command timeout must bring the wheels to rest
    p, cmd = drive_probe(vx=0.5)
    node = rover_kinematics_node.RoverKinematicsNode()
    with ros.running(node, p):
        settle(2.0)
        cmd["on"] = False
        settle(3.0)
        speeds = p.data("wheel_controller/commands", last=5)
    assert peak(speeds) < 0.2


def test_nan_forward_speed_command_does_not_drive(ros):
    p, cmd = drive_probe(vx=NAN)
    node = rover_kinematics_node.RoverKinematicsNode()
    with ros.running(node, p):
        settle(3.0)
        speeds = p.data("wheel_controller/commands", last=10)
    assert peak(speeds) < 0.05


def test_nan_yaw_command_does_not_steer(ros):
    p, cmd = drive_probe(vx=0.5, wz=NAN)
    node = rover_kinematics_node.RoverKinematicsNode()
    with ros.running(node, p):
        settle(3.5)
        angles = p.data("steer_controller/commands", last=10)
    assert peak(angles) < 0.05


def test_nan_steering_rate_in_explicit_mode_does_not_sweep(ros):
    p, cmd = drive_probe(vx=0.0, wz=NAN)
    node = rover_kinematics_node.RoverKinematicsNode()
    with ros.running(node, p):
        settle(0.5)
        p.mode_pub.publish(String(data="explicit"))
        settle(3.0)
        angles = p.data("steer_controller/commands", last=10)
    assert peak(angles) < 0.05


KIN_MAIN = "from rover_gazebo.rover_kinematics_node import main; main()"


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_exit_sends_zero_wheel_speeds(ros, sig):
    p, cmd = drive_probe(vx=0.5)
    with ros.running(p):
        node = NodeProcess([sys.executable, "-c", KIN_MAIN])
        wait_for(
            lambda: p.count("wheel_controller/commands") >= 40, 30, "the node to start driving"
        )
        node.stop(sig)
        settle(0.5)
        rows = p.data("wheel_controller/commands")
    assert peak(rows[:-3]) > 1.0  # it really was driving
    assert peak(rows[-1:]) < 0.05  # and the last thing it said was stop


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_exits_on_a_signal_when_simulated_time_has_stopped(sig):
    # with use_sim_time and no /clock the timers never fire, the node must still leave
    node = NodeProcess([sys.executable, "-c", KIN_MAIN, "--ros-args", "-p", "use_sim_time:=true"])
    wait_for(lambda: "wheelbase" in node.output(), 30, "the node to start")
    assert_clean_exit(node.stop(sig, timeout=8), node.output())


def test_zero_update_rate_refuses_to_start_with_a_clear_message():
    node = NodeProcess([sys.executable, "-c", KIN_MAIN, "--ros-args", "-p", "update_rate:=0.0"])
    code = node.wait_exit(60)
    out = node.output()
    assert code not in (None, 0)
    assert "update_rate must be greater than zero" in out
    assert "ZeroDivisionError" not in out


# ------------------------------------------------------------------ rocker nodes
def joint_states(names, pos, vel):
    def make():
        m = JointState()
        m.name = list(names)
        m.position = list(pos)
        m.velocity = list(vel)
        return m

    return make


def make_state_probe(names):
    p = Probe()
    state = {"pos": [0.0] * len(names), "vel": [0.0] * len(names)}
    p.every(
        0.01, lambda: joint_states(names, state["pos"], state["vel"])(), JointState, "joint_states"
    )
    p.listen("rocker_coupling_controller/commands", Float64MultiArray)
    return p, state


def test_coupling_holds_zero_torque_at_rest(ros):
    p, state = make_state_probe(ROCKER_ORDER)
    node = rocker_coupling_node.RockerCouplingNode()
    with ros.running(node, p):
        settle(1.5)
        tau = p.data("rocker_coupling_controller/commands", last=20)
    assert tau and peak(tau) < 1.0


def test_coupling_nan_joint_position_does_not_command_full_torque(ros):
    p, state = make_state_probe(ROCKER_ORDER)
    node = rocker_coupling_node.RockerCouplingNode()
    with ros.running(node, p):
        settle(1.5)
        state["pos"][0] = NAN
        settle(1.0)
        tau = p.data("rocker_coupling_controller/commands", last=20)
    assert peak(tau) < 1.0


def test_hold_nan_joint_position_does_not_command_full_torque(ros):
    p, state = make_state_probe([rocker_hold_node.JOINT])
    node = rocker_hold_node.RockerHoldNode()
    with ros.running(node, p):
        settle(1.5)
        state["pos"][0] = NAN
        settle(1.0)
        tau = p.data("rocker_coupling_controller/commands", last=20)
    assert peak(tau) < 1.0


# ------------------------------------------------------------------ explicit PID node
def pid_probe():
    names = list(STEER_JOINTS + WHEEL_JOINTS)
    p, state = make_state_probe(names)
    p.listen("steer_pid_controller/commands", Float64MultiArray)
    p.listen("wheel_pid_controller/commands", Float64MultiArray)
    p.every(
        0.02,
        lambda: Float64MultiArray(data=[0.0] * 4),
        Float64MultiArray,
        "explicit_pid_control/steer_target",
    )
    p.every(
        0.02,
        lambda: Float64MultiArray(data=[0.0] * 4),
        Float64MultiArray,
        "explicit_pid_control/wheel_target",
    )
    odom = {"wz": 0.0}

    def odom_msg():
        m = Odometry()
        m.twist.twist.angular.z = odom["wz"]
        return m

    p.every(0.02, odom_msg, Odometry, "odom")
    p.mode_pub = p.create_publisher(String, "rover/steer_mode", MODE_QOS)
    return p, state, odom, names


def efforts(p, last=20):
    return p.data("steer_pid_controller/commands", last) + p.data(
        "wheel_pid_controller/commands", last
    )


def test_pid_node_is_quiet_with_zero_targets_and_zero_state(ros):
    p, state, odom, names = pid_probe()
    node = control_node.ExplicitPidControlNode()
    with ros.running(node, p):
        settle(0.5)
        p.mode_pub.publish(String(data="explicit_pid"))
        settle(1.5)
        e = efforts(p)
    assert e and peak(e) < 1.0


def test_pid_node_ignores_nan_odometry_yaw_rate(ros):
    # the one case the authors already guarded, kept as a control
    p, state, odom, names = pid_probe()
    node = control_node.ExplicitPidControlNode()
    with ros.running(node, p):
        settle(0.5)
        p.mode_pub.publish(String(data="explicit_pid"))
        settle(0.8)
        odom["wz"] = NAN
        settle(1.0)
        e = efforts(p)
    assert e and peak(e) < 1.0


@pytest.mark.parametrize("which", ["steer_velocity", "steer_position", "wheel_velocity"])
def test_pid_node_nan_joint_state_does_not_command_full_effort(ros, which):
    p, state, odom, names = pid_probe()
    node = control_node.ExplicitPidControlNode()
    index = {"steer_velocity": 0, "steer_position": 0, "wheel_velocity": 4}[which]
    key = "vel" if which.endswith("velocity") else "pos"
    with ros.running(node, p):
        settle(0.5)
        p.mode_pub.publish(String(data="explicit_pid"))
        settle(1.0)
        state[key][index] = NAN
        settle(1.0)
        e = efforts(p)
    assert peak(e) < 1.0


# ------------------------------------------------------------------ teleop key logic
def teleop_probe():
    p = Probe()
    p.listen("cmd_vel", TwistStamped)
    p.listen("rover/steer_mode", String, MODE_QOS)
    p.aim_pub = p.create_publisher(Float64, "rover/steer_aim", 10)
    return p


def last_twist(p):
    return p.rx["cmd_vel"][-1][1]


def teleop_drive(ros, mode, fwd, turn, boost=False, aim=None, recentre=False):
    p = teleop_probe()
    core = TeleopCore()
    with ros.running(core, p):
        core.set_mode(mode)
        if aim is not None:
            core.aim = aim
        if recentre:
            core.recentre_on()
        core.drive(fwd, turn, boost)
        settle(0.4)
        return last_twist(p), core


def test_mode_keys_map_one_to_five():
    assert MODE_KEYS == {
        "1": "ackermann",
        "2": "crab",
        "3": "spot",
        "4": "explicit",
        "5": "explicit_pid",
    }


def test_set_mode_announces_the_mode_on_the_latched_topic(ros):
    p = teleop_probe()
    core = TeleopCore()
    with ros.running(core, p):
        core.set_mode("crab")
        settle(0.4)
        assert p.rx["rover/steer_mode"][-1][1].data == "crab"


def test_ackermann_keys_give_forward_speed_and_yaw_rate(ros):
    t, _ = teleop_drive(ros, "ackermann", 1.0, 0.5)
    assert t.twist.linear.x == pytest.approx(1.0)
    assert t.twist.angular.z == pytest.approx(0.5)
    assert t.header.frame_id == "base_footprint"
    assert t.header.stamp.sec >= 0


def test_boost_multiplies_speed_but_not_the_yaw_rate(ros):
    t, _ = teleop_drive(ros, "ackermann", 1.0, 0.5, boost=True)
    assert t.twist.linear.x == pytest.approx(2.5)
    assert t.twist.angular.z == pytest.approx(0.5)


def test_reverse_gives_negative_speed(ros):
    t, _ = teleop_drive(ros, "ackermann", -1.0, 0.0)
    assert t.twist.linear.x == pytest.approx(-1.0)


def test_crab_keys_give_forward_and_sideways_speed(ros):
    t, _ = teleop_drive(ros, "crab", 1.0, -0.5)
    assert t.twist.linear.x == pytest.approx(1.0)
    assert t.twist.linear.y == pytest.approx(-0.5)
    assert t.twist.angular.z == 0.0


def test_spot_keys_only_spin_and_forward_does_nothing(ros):
    t, _ = teleop_drive(ros, "spot", 1.0, 1.0)
    assert t.twist.linear.x == 0.0
    assert t.twist.angular.z == pytest.approx(0.7854)
    boosted, _ = teleop_drive(ros, "spot", 0.0, 1.0, boost=True)
    assert boosted.twist.angular.z == pytest.approx(0.7854 * 2.5)


@pytest.mark.parametrize("mode", ["explicit", "explicit_pid"])
def test_explicit_keys_roll_the_wheels_and_sweep_at_a_fixed_rate(ros, mode):
    t, _ = teleop_drive(ros, mode, 1.0, 1.0, boost=True)
    assert t.twist.linear.x == pytest.approx(2.5)  # boost speeds the wheels
    assert t.twist.angular.z == pytest.approx(0.2618)  # and never the aiming rate


def test_recentre_sweeps_back_toward_straight_at_the_sweep_rate(ros):
    t, core = teleop_drive(ros, "explicit", 0.0, 0.0, aim=0.5, recentre=True)
    assert t.twist.angular.z == pytest.approx(-0.2618)
    assert core.recentre is True


def test_recentre_ends_when_the_aim_is_close_enough_to_zero(ros):
    t, core = teleop_drive(ros, "explicit", 0.0, 0.0, aim=0.003, recentre=True)
    assert t.twist.angular.z == 0.0
    assert core.recentre is False
