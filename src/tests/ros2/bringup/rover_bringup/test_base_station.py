"""base_station.launch.py: its nodes start, and take every setting of base_station.yaml."""

import os
import signal
import socket
import subprocess

import pytest
import yaml
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from rcl_interfaces.srv import ListParameters
from rover_test_utils import Probe, unknown_parameters, wait_for

pytestmark = pytest.mark.ros

SETTINGS = yaml.safe_load(
    open(os.path.join(get_package_share_directory("rover_bringup"), "config", "base_station.yaml"))
)
PORT = 8799


class Declared:
    """A running node as unknown_parameters reads one."""

    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


def listening():
    with socket.socket() as probe:
        return probe.connect_ex(("127.0.0.1", PORT)) == 0


def test_the_base_station_starts_with_its_settings(ros):
    try:
        get_package_prefix("foxglove_bridge")
    except PackageNotFoundError:
        pytest.skip("foxglove_bridge is not installed, run ./rover setup")
    command = ["ros2", "launch", "rover_bringup", "base_station.launch.py"]
    command += [f"port:={PORT}", "sim_camera:=/camera/image_raw"]
    launch = subprocess.Popen(command, start_new_session=True)
    try:
        probe = Probe("base_station_probe")
        with ros.running(probe):
            wait_for(listening, 30, "the bridge to listen")
            for name, block in SETTINGS.items():
                client = probe.create_client(ListParameters, f"{name}/list_parameters")
                assert client.wait_for_service(timeout_sec=30), name
                future = client.call_async(ListParameters.Request())
                wait_for(future.done, 30, f"the parameters of {name}")
                node = Declared(future.result().result.names)
                assert unknown_parameters(node, block["ros__parameters"]) == [], name
            wait_for(lambda: "teleop_keys" in probe.get_node_names(), 30, "teleop_keys")
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        launch.wait(timeout=30)
