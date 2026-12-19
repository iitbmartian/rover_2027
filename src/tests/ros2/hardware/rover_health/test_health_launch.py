"""health.launch.py starts all four nodes, and the power verdict shows the fake box as healthy."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.qos import qos_profile_sensor_data
from rover_msgs.msg import BatteryReadings, ComputerReadings
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract, wait_for

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_health"))
FAKE_FILE = Path(get_package_share_directory("rover_fakes")) / "config" / "fake_power_box.yaml"
NODES = ["power_box_bridge", "computer_monitor_pi", "power_health", "computer_health"]


def test_the_launch_starts_all_four_nodes_as_the_contract_says(ros):
    launch = NodeProcess(
        ["ros2", "launch", "rover_health", "health.launch.py", f"params:={FAKE_FILE}"]
    )  # the fake file points the bridge at the fake box
    fake = NodeProcess(
        [
            "ros2",
            "run",
            "rover_fakes",
            "fake_power_box",
            "--ros-args",
            "--params-file",
            str(FAKE_FILE),
        ]
    )
    probe = Probe("health_launch_probe")
    probe.listen("health/battery", BatteryReadings, qos_profile_sensor_data)  # best effort
    probe.listen("health/computers/pi", ComputerReadings, qos_profile_sensor_data)
    probe.listen("health/power", DiagnosticArray, 10)
    try:
        with ros.running(probe):
            wait_for(lambda: probe.count("health/battery"), 30, "a battery reading")
            wait_for(lambda: probe.count("health/computers/pi"), 30, "a computer reading")
            wait_for(lambda: probe.count("health/power"), 30, "a power verdict")
            top = probe.messages("health/power")[-1].status[0]
            assert top.level in (DiagnosticStatus.OK, DiagnosticStatus.WARN)
            contract = load_contract(SHARE / "contract.yaml", by="all")
            assert contract_problems(probe, contract, NODES, timeout=30) == []
    finally:
        fake.stop()
        launch.stop()
