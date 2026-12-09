"""sensors.launch.py starts the nodes of every board, or those of the boards named."""

import pytest
from rover_test_utils import NodeProcess, Probe, wait_for

pytestmark = pytest.mark.rostest

ALL = {f"{kind}_sensor" for kind in ("wheel", "wrist", "base", "gripper", "odrive")}


def running(probe):
    return {name for name, _ in probe.get_node_names_and_namespaces()}


def test_it_starts_a_sensor_node_for_every_kind_of_board(ros):
    launch = NodeProcess(["ros2", "launch", "rover_sensors", "sensors.launch.py"])
    probe = Probe("sensors_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: ALL <= running(probe), 30, "the sensor nodes")
    finally:
        launch.stop()
