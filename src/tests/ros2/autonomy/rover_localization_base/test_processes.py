"""The installed programs: bad parameters are refused by name, and an interrupt exits cleanly."""

import signal
import sys
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rover_localization_base.steer_wheel_relay_node import SteerWheelRelayNode
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for

pytestmark = pytest.mark.ros

NODES = [
    "steer_wheel_splitter",
    "steer_wheel_relay",
    "wheel_body_velocity",
    "covariance_relay",
    "gps_relay",
]


def command(executable, *parameters):
    # the program itself, without ros2 run in between, so the exit code is the node's
    program = (
        Path(get_package_prefix("rover_localization_base"))
        / "lib"
        / "rover_localization_base"
        / executable
    )
    argv = [sys.executable, str(program), "--ros-args"]
    for parameter in parameters:
        argv += ["-p", parameter]
    return argv


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
@pytest.mark.parametrize("executable", NODES)
def test_an_interrupted_node_exits_without_a_traceback(ros, executable, sig):
    probe = Probe("watcher")
    with ros.running(probe), NodeProcess(command(executable)) as node:
        wait_for(lambda: executable in probe.get_node_names(), 30, executable)
        assert_clean_exit(node.stop(sig), node.output())


@pytest.mark.parametrize(
    "executable,parameter,name",
    [
        ("wheel_body_velocity", "publish_rate:=0.0", "publish_rate"),
        ("gps_relay", "horizontal_variance:=0.0", "horizontal_variance"),
        ("gps_relay", "vertical_variance:=.nan", "vertical_variance"),
        ("wheel_body_velocity", "publish_rate:=-5.0", "publish_rate"),
        ("steer_wheel_relay", "wheel:=wheel_xx", "wheel"),
        ("steer_wheel_relay", "wheel_radius:=0.0", "wheel_radius"),
        ("steer_wheel_relay", "noise_stddev:=-1.0", "noise_stddev"),
        ("steer_wheel_relay", "steer_noise_stddev:=.nan", "steer_noise_stddev"),
        ("steer_wheel_relay", "noise_mean:=.inf", "noise_mean"),
        ("steer_wheel_splitter", "kinematics_file:=/no/such.yaml", "kinematics_file"),
    ],
)
def test_a_bad_parameter_stops_the_node_and_is_named(executable, parameter, name):
    with NodeProcess(command(executable, parameter)) as node:
        assert node.wait_exit(60) not in (None, 0)
        assert f"parameter {name}" in node.output()


@pytest.mark.parametrize(
    "name,value,accepted",
    [
        ("noise_stddev", -1.0, False),
        ("noise_mean", -1.0, True),
        ("wheel_radius", 0.0, False),
        ("wheel_radius", 0.2, True),
    ],
)
def test_bad_values_are_refused_while_running(ros, name, value, accepted):
    probe, node = Probe("setter"), SteerWheelRelayNode()
    with ros.running(node, probe):
        client = probe.create_client(SetParameters, "steer_wheel_relay/set_parameters")
        assert client.wait_for_service(timeout_sec=10)
        kind = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
        future = client.call_async(
            SetParameters.Request(parameters=[Parameter(name=name, value=kind)])
        )
        wait_for(future.done, 10, "the parameter service")
        assert future.result().results[0].successful is accepted
