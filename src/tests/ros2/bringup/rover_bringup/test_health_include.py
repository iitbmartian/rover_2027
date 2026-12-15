"""health.launch.py of rover_bringup passes its arguments on and brings up the health nodes."""

import pytest
from diagnostic_msgs.msg import DiagnosticArray
from rover_test_utils import NodeProcess, Probe, wait_for

pytestmark = pytest.mark.rostest


def test_the_include_starts_the_nodes_it_is_asked_for_and_only_those(ros):
    launch = NodeProcess(
        [
            "ros2", "launch", "rover_bringup", "health.launch.py",
            "nodes:=computer_monitor,computer_health,health_summary",
        ]
    )  # fmt: skip
    probe = Probe("health_include_probe")
    probe.listen("health/computers", DiagnosticArray, 10)
    probe.listen("health/summary", DiagnosticArray, 10)
    probe.listen("health/power", DiagnosticArray, 10)
    try:
        with ros.running(probe):
            wait_for(lambda: probe.count("health/computers"), 30, "the computers verdict")
            wait_for(lambda: probe.count("health/summary"), 30, "the summary")
            assert probe.count("health/power") == 0, "power_health was not asked for"
    finally:
        launch.stop()
