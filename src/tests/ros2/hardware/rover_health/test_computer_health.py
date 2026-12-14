"""computer_health turns the readings of the watched computers into health/computers."""

import pytest
from diagnostic_msgs.msg import DiagnosticArray
from rover_health.managers.computer_health_node import ComputerHealthNode
from rover_health.settings import PackageFiles
from rover_msgs.msg import ComputerReadings
from rover_test_utils import Probe, wait_for

pytestmark = pytest.mark.ros

FILES = PackageFiles()
TOPIC = "health/computers"


def node(*extra):
    args = FILES.arguments("computer_health")
    return ComputerHealthNode(cli_args=[*args, "-p", "rate:=20.0", *extra])


def probe():
    p = Probe("computer_probe")
    p.listen(TOPIC, DiagnosticArray, 10)
    # the exact name of config/names.yaml: the node's arguments remap computer_readings/pi to it
    p.reading = p.create_publisher(ComputerReadings, "health/computers/pi", 10)
    return p


def state(p):
    top = p.messages(TOPIC)[-1].status[0]
    return {v.key: v.value for v in top.values}["state"]


def publish_until(p, reading, wanted):
    """Publish reading until the verdict says wanted: one sent before discovery is lost."""

    def sent_and_seen():
        p.reading.publish(reading)
        return p.count(TOPIC) and state(p) == wanted

    wait_for(sent_and_seen, 5, wanted, interval=0.1)


def test_a_computer_that_never_publishes_is_silent(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        wait_for(lambda: p.count(TOPIC) and state(p) == "silent", 5, "silent")


def test_a_healthy_reading_is_ok_and_the_computer_has_its_own_row(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        publish_until(p, ComputerReadings(name="pi", cpu_temperature=50.0), "ok")
        assert [s.name for s in p.messages(TOPIC)[-1].status] == [
            "health/computers",
            "health/computers/pi",
        ]


def test_a_hot_cpu_and_an_under_voltage_are_reported(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        publish_until(p, ComputerReadings(name="pi", cpu_temperature=75.0), "hot")
        reading = ComputerReadings(name="pi", cpu_temperature=50.0, under_voltage=True)
        publish_until(p, reading, "under_voltage")


def test_a_computer_that_is_not_watched_is_ignored(ros):
    p, n = probe(), node("-p", "watched:=[jetson]")
    with ros.running(p, n):
        p.reading.publish(ComputerReadings(name="pi", cpu_temperature=50.0))
        wait_for(lambda: p.count(TOPIC) > 3, 5, "verdicts")
        names = [s.name for s in p.messages(TOPIC)[-1].status]
    assert names == ["health/computers", "health/computers/jetson"]
    assert state(p) == "silent"


def test_a_node_without_its_files_stops_and_names_the_missing_parameter(ros):
    with pytest.raises(ValueError, match="is not set"):
        ComputerHealthNode()
