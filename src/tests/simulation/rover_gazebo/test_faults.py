"""Bad input, bad parameters and shutdown of the suspension node, with fake neighbours.

The rule: a value that is not finite never becomes a command. The same rules of the drive stack are
tested with rover_mobility and the adapter.
"""

import signal
import sys

import pytest
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rover_gazebo.rocker_coupling_node import RockerCouplingNode
from rover_gazebo.suspension import JOINTS
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, settle, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

pytestmark = pytest.mark.ros

NAN = float("nan")
COMMAND = [sys.executable, "-c", "from rover_gazebo.rocker_coupling_node import main; main()"]
TORQUE = "rocker_coupling_controller/commands"


def peak(rows):
    return max((abs(v) for row in rows for v in row), default=0.0)


def test_the_node_leaves_when_simulated_time_never_started():
    with NodeProcess([*COMMAND, "--ros-args", "-p", "use_sim_time:=true"]) as node:
        wait_for(lambda: "constraint" in node.output(), 30, "the node to start")
        assert_clean_exit(node.stop(signal.SIGINT, timeout=10), node.output())


def test_a_rate_that_is_not_above_zero_stops_with_a_clear_message():
    with NodeProcess([*COMMAND, "--ros-args", "-p", "update_rate:=-5.0"]) as node:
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
    "name,value,accepted",
    [("stiffness", -1.0, False), ("stiffness", 9000.0, True), ("update_rate", 100.0, False)],
)
def test_bad_parameter_values_are_refused_while_running(ros, name, value, accepted):
    probe, node = Probe("setter"), RockerCouplingNode()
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
    probe.listen(TORQUE, Float64MultiArray)
    with ros.running(node, probe):
        probe.wait_for_messages(TORQUE, 50, timeout=20)
        state[key] = NAN
        settle(0.5)
        count = probe.count(TORQUE)
        settle(1.0)
        assert probe.count(TORQUE) == count
        assert peak(probe.data(TORQUE)) < 1.0
        state[key] = 0.0
        wait_for(lambda: probe.count(TORQUE) > count + 20, 10, "recovery")
