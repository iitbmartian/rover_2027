"""sensors.launch.py starts the node of every board, or those of the boards named."""

import pytest
from configs_values import SENSOR_ACTUATOR_BOARDS
from rover_test_utils import NodeProcess, Probe, wait_for

pytestmark = pytest.mark.rostest

ALL = {f"{board}_sensor" for board in SENSOR_ACTUATOR_BOARDS}


def running(probe):
    return {name for name, _ in probe.get_node_names_and_namespaces()}


def test_it_starts_a_sensor_node_for_every_board(ros):
    launch = NodeProcess(["ros2", "launch", "rover_sensors", "sensors.launch.py"])
    probe = Probe("sensors_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: running(probe) >= ALL, 30, "the sensor nodes")
    finally:
        launch.stop()
