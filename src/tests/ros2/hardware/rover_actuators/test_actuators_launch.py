"""actuators.launch.py starts the nodes of the boards named, and no other."""

import pytest
from rover_test_utils import NodeProcess, Probe, wait_for

pytestmark = pytest.mark.rostest


def running(probe):
    return {name for name, _ in probe.get_node_names_and_namespaces()}


def test_boards_starts_only_the_nodes_that_serve_them(ros):
    launch = NodeProcess(
        ["ros2", "launch", "rover_actuators", "actuators.launch.py", "boards:=shoulder"]
    )
    probe = Probe("actuators_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: {"shoulder_actuator"} <= running(probe), 30, "nodes")
            assert not running(probe) & {"elbow_actuator", "wrist_actuator", "base_actuator"}
    finally:
        launch.stop()
