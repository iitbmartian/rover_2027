"""Bad input, bad parameters and shutdown, on the real nodes with fake neighbours.

The rule: a value that is not finite never becomes a full command, and a node that leaves does not
leave the wheels turning.
"""

import signal
import sys

import pytest
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rover_gazebo.control_node import ExplicitPidControlNode
from rover_gazebo.explicit_pid import STEER_JOINTS, WHEEL_JOINTS
from rover_gazebo.rocker_coupling_node import RockerCouplingNode
from rover_gazebo.rover_kinematics_node import RoverKinematicsNode
from rover_gazebo.suspension import JOINTS
from rover_ros_utils.qos import LATCHED
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, settle, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

pytestmark = pytest.mark.ros

NAN = float("nan")
MAIN = "from rover_gazebo.{} import main; main()"


def peak(rows):
    return max((abs(v) for row in rows for v in row), default=0.0)


def command_probe(values):
    """A probe publishing cmd_vel at 20 Hz from the mutable dict values."""
    probe = Probe("commander")
    probe.listen("steer_controller/commands", Float64MultiArray)
    probe.listen("wheel_controller/commands", Float64MultiArray)
    pub = probe.create_publisher(TwistStamped, "cmd_vel", 10)

    def send():
        msg = TwistStamped()
        msg.twist.linear.x = values.get("x", 0.0)
        msg.twist.angular.z = values.get("z", 0.0)
        pub.publish(msg)

    probe.create_timer(0.05, send)
    probe.mode = probe.create_publisher(String, "rover/steer_mode", LATCHED)
    return probe


def drive_for(ros, values, mode=None, seconds=3.0):
    probe, node = command_probe(values), RoverKinematicsNode()
    with ros.running(node, probe):
        if mode:
            settle(0.5)
            probe.mode.publish(String(data=mode))
        settle(seconds)
        return (
            probe.data("steer_controller/commands", 10),
            probe.data("wheel_controller/commands", 10),
        )


def test_a_good_command_drives(ros):
    _, wheels = drive_for(ros, {"x": 0.5})
    assert peak(wheels) == pytest.approx(0.5 / 0.14985, rel=0.05)


@pytest.mark.parametrize("values", [{"x": NAN}, {"x": float("inf")}, {"x": 0.5, "z": NAN}])
def test_a_command_that_is_not_finite_is_ignored(ros, values):
    steer, wheels = drive_for(ros, values)
    assert peak(wheels) < 0.05 and peak(steer) < 0.05


def test_a_steering_rate_that_is_not_finite_does_not_sweep(ros):
    steer, _ = drive_for(ros, {"z": NAN}, mode="explicit")
    assert peak(steer) < 0.05


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_wheels_are_commanded_to_zero_on_exit(ros, sig):
    probe = command_probe({"x": 0.5})
    command = [sys.executable, "-c", MAIN.format("rover_kinematics_node")]
    with ros.running(probe), NodeProcess(command) as node:
        wait_for(lambda: peak(probe.data("wheel_controller/commands", 3)) > 3.0, 40, "driving")
        code = node.stop(sig)
        settle(0.5)
        last = probe.data("wheel_controller/commands", 1)
    assert_clean_exit(code, node.output())
    assert peak(last) == 0.0


def test_a_node_leaves_when_simulated_time_never_started():
    command = [sys.executable, "-c", MAIN.format("rover_kinematics_node")]
    with NodeProcess([*command, "--ros-args", "-p", "use_sim_time:=true"]) as node:
        wait_for(lambda: "wheelbase" in node.output(), 30, "the node to start")
        assert_clean_exit(node.stop(signal.SIGINT, timeout=10), node.output())


@pytest.mark.parametrize(
    "module,rate", [("rover_kinematics_node", "0.0"), ("rocker_coupling_node", "-5.0"),
                    ("control_node", "0.0")]
)  # fmt: skip
def test_a_rate_that_is_not_above_zero_stops_with_a_clear_message(module, rate):
    command = [sys.executable, "-c", MAIN.format(module)]
    with NodeProcess([*command, "--ros-args", "-p", f"update_rate:={rate}"]) as node:
        assert node.wait_exit(60) not in (None, 0)
        assert "update_rate must be greater than zero" in node.output()
        assert "ZeroDivisionError" not in node.output()


def set_parameter(probe, node_name, name, value):
    client = probe.create_client(SetParameters, f"{node_name}/set_parameters")
    assert client.wait_for_service(timeout_sec=10)
    request = SetParameters.Request()
    kind = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
    request.parameters = [ParameterMsg(name=name, value=kind)]
    future = client.call_async(request)
    wait_for(future.done, 10, "the parameter service")
    return future.result().results[0]


@pytest.mark.parametrize(
    "node_class,name,value,accepted",
    [
        (RockerCouplingNode, "stiffness", -1.0, False),
        (RockerCouplingNode, "stiffness", 9000.0, True),
        (RockerCouplingNode, "update_rate", 100.0, False),
        (RoverKinematicsNode, "max_speed", NAN, False),
        (ExplicitPidControlNode, "wheel_kp", -3.0, False),
        (ExplicitPidControlNode, "chassis_yaw_kd", -15.0, True),
    ],
)
def test_bad_parameter_values_are_refused_while_running(ros, node_class, name, value, accepted):
    probe, node = Probe("setter"), node_class()
    with ros.running(node, probe):
        assert set_parameter(probe, node.get_name(), name, value).successful is accepted


def joint_probe(names, state):
    probe = Probe("joints")

    def sample():
        msg = JointState(name=list(names))
        msg.position = [state["pos"]] + [0.0] * (len(names) - 1)
        msg.velocity = [state["vel"]] + [0.0] * (len(names) - 1)
        return msg

    probe.every(0.01, sample, JointState, "joint_states")
    return probe


@pytest.mark.parametrize("key", ["pos", "vel"])
def test_the_coupling_gives_no_new_torque_for_a_bad_reading(ros, key):
    state = {"pos": 0.0, "vel": 0.0}
    probe, node = joint_probe(JOINTS, state), RockerCouplingNode()
    probe.listen("rocker_coupling_controller/commands", Float64MultiArray)
    with ros.running(node, probe):
        probe.wait_for_messages("rocker_coupling_controller/commands", 50, timeout=20)
        state[key] = NAN
        settle(0.5)
        count = probe.count("rocker_coupling_controller/commands")
        settle(1.0)
        assert probe.count("rocker_coupling_controller/commands") == count
        assert peak(probe.data("rocker_coupling_controller/commands")) < 1.0
        state[key] = 0.0
        wait_for(
            lambda: probe.count("rocker_coupling_controller/commands") > count + 20, 10, "recovery"
        )


@pytest.mark.parametrize("key", ["pos", "vel"])
def test_the_pid_gives_no_new_torque_for_a_bad_reading(ros, key):
    state = {"pos": 0.0, "vel": 0.0}
    probe, node = joint_probe(STEER_JOINTS + WHEEL_JOINTS, state), ExplicitPidControlNode()
    for topic in ("steer_pid_controller/commands", "wheel_pid_controller/commands"):
        probe.listen(topic, Float64MultiArray)
    for topic in ("explicit_pid_control/steer_target", "explicit_pid_control/wheel_target"):
        probe.every(0.02, lambda: Float64MultiArray(data=[0.0] * 4), Float64MultiArray, topic)
    mode = probe.create_publisher(String, "rover/steer_mode", LATCHED)
    with ros.running(node, probe):
        mode.publish(String(data="explicit_pid"))
        probe.wait_for_messages("steer_pid_controller/commands", 50, timeout=20)
        state[key] = NAN
        settle(0.5)
        count = probe.count("steer_pid_controller/commands")
        settle(1.0)
        assert probe.count("steer_pid_controller/commands") == count
        assert peak(probe.data("steer_pid_controller/commands")) < 1.0
