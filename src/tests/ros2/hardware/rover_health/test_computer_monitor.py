"""The monitor publishes the computer it runs on and logs a line."""

import math

import pytest
from rclpy.qos import qos_profile_sensor_data
from rover_health.computer.computer_monitor_node import ComputerMonitorNode
from rover_health.settings import PackageFiles
from rover_msgs.msg import ComputerReadings
from rover_test_utils import Probe, wait_for

pytestmark = pytest.mark.ros

FILES = PackageFiles()


def monitor(*extra):
    args = FILES.arguments("computer_monitor")
    return ComputerMonitorNode(cli_args=[*args, *extra])


def test_it_publishes_the_name_of_the_computer_and_a_reading(ros):
    probe = Probe("computer_probe")
    probe.listen("health/computers/pi", ComputerReadings, qos_profile_sensor_data)  # best effort
    node = monitor("-p", "rate:=20.0", "-p", "probe_root:=/nonexistent")
    with ros.running(probe, node):
        wait_for(lambda: probe.count("health/computers/pi"), 5, "a reading")
        reading = probe.messages("health/computers/pi")[-1]
    assert reading.name == "pi"
    assert math.isnan(reading.cpu_temperature)  # nothing to read under /nonexistent
    assert not reading.throttled and not reading.under_voltage


def test_a_computer_that_is_not_in_the_file_stops_the_node_and_names_it(ros):
    with pytest.raises(ValueError, match="no_such_computer"):
        monitor("-p", "computer:=no_such_computer")


def test_a_node_without_its_files_stops_and_names_the_missing_parameter(ros):
    with pytest.raises(ValueError, match="is not set"):
        ComputerMonitorNode()
