"""The real nodes declare every setting they are given, and hold the value that was given.

ROS and RTAB-Map ignore a misspelt or mistyped setting without a word.
"""

import os
import signal

import pytest
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import parameter_value_to_python
from rover_test_utils import NodeProcess, Probe, unknown_parameters, wait_for
from slam_description import nodes

pytestmark = pytest.mark.rostest

# between them these start every node of the launch file, with every block of the settings file
CONFIGURATIONS = {
    "visual": {"odom_source": "visual", "dense_map": "true"},
    "lidar": {"odom_source": "lidar"},
    "ekf_localization": {"odom_source": "ekf", "localization": "true"},
    "ground_truth": {},
}


class Declared:
    """The parameter names of a node in another process, as unknown_parameters asks for them."""

    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


def call(probe, kind, service, request):
    client = probe.create_client(kind, service)
    assert client.wait_for_service(timeout_sec=30), service
    future = client.call_async(request)
    wait_for(future.done, 30, service)
    probe.destroy_client(client)
    return future.result()


def check(probe, node, expected):
    names = call(probe, ListParameters, f"{node}/list_parameters", ListParameters.Request())
    assert unknown_parameters(Declared(names.result.names), expected) == [], node
    request = GetParameters.Request(names=sorted(expected))
    values = call(probe, GetParameters, f"{node}/get_parameters", request).values
    held = {n: parameter_value_to_python(v) for n, v in zip(request.names, values, strict=True)}
    assert held == expected, node


@pytest.mark.limit(150)
@pytest.mark.parametrize("name", CONFIGURATIONS)
def test_every_node_holds_the_settings_it_is_given(ros, tmp_path, name):
    arguments = {**CONFIGURATIONS[name], "database_path": str(tmp_path / "slam.db")}
    expected = nodes(**arguments)
    command = ["ros2", "launch", "rover_slam", "slam.launch.py"]
    command += [f"{key}:={value}" for key, value in arguments.items()]
    # a home of its own, so nothing under ~/.ros is touched; rtabmap_viz needs no display
    env = {"HOME": str(tmp_path), "ROS_LOG_DIR": str(tmp_path), "QT_QPA_PLATFORM": "offscreen"}
    probe = Probe("parameter_reader")
    with ros.running(probe), NodeProcess(command, env=env) as launch:
        for executable, node in expected.items():
            full = os.path.join("/", node["namespace"], executable.removesuffix(".py"))
            check(probe, full, node["params"])
        launch.stop(signal.SIGINT, timeout=40)
