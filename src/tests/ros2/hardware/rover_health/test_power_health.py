"""power_health turns readings into the verdict on health/power, and says when they stop."""

import pytest
from diagnostic_msgs.msg import DiagnosticArray
from rover_health.managers.power_health_node import PowerHealthNode
from rover_health.settings import PackageFiles
from rover_msgs.msg import BatteryReadings, PowerBoxReadings
from rover_test_utils import Probe, settle, wait_for

pytestmark = pytest.mark.ros

FILES = PackageFiles()
TOPIC = "health/power"


def node(*extra):
    args = FILES.arguments("power_health")
    return PowerHealthNode(cli_args=[*args, "-p", "rate:=20.0", *extra])


def probe():
    p = Probe("power_probe")
    p.listen(TOPIC, DiagnosticArray, 10)
    p.battery = p.create_publisher(BatteryReadings, "health/battery", 10)
    p.box = p.create_publisher(PowerBoxReadings, "health/power_box", 10)
    return p


def send(p, voltage=24.6, bms_age=0.4, uptime=3600):
    battery = BatteryReadings(voltage=voltage, current=3.2, soc=0.8, bms_age=bms_age)
    battery.cell_voltages = [4.1] * 6
    battery.cell_temperatures = [31.0, 29.0]
    battery.charge_mos = battery.discharge_mos = 1
    box = PowerBoxReadings(temperature=27.0, humidity=55.0, uptime=uptime, wifi_rssi=-61)
    p.battery.publish(battery)
    p.box.publish(box)


def state(p):
    top = p.messages(TOPIC)[-1].status[0]
    return top.name, {v.key: v.value for v in top.values}["state"]


def test_nothing_received_is_link_lost(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        wait_for(lambda: p.count(TOPIC), 5, "a verdict")
        assert state(p) == ("health/power", "link_lost")


def test_good_readings_are_ok_and_the_rows_follow_the_domain(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        wait_for(lambda: p.count(TOPIC), 5, "a verdict")
        send(p)
        wait_for(lambda: state(p)[1] == "ok", 5, "ok")
        names = [s.name for s in p.messages(TOPIC)[-1].status]
    assert names == [
        "health/power",
        "health/power/battery",
        "health/power/power_box",
        "health/power/link",
    ]


def test_a_low_voltage_is_a_low_battery(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        send(p, voltage=21.0)
        wait_for(lambda: p.count(TOPIC) and state(p)[1] == "low_battery", 5, "low_battery")


def test_packets_that_stop_give_link_lost_after_the_timeout(ros):
    p, n = probe(), node("-p", "packet_timeout:=0.5")
    with ros.running(p, n):
        send(p)
        wait_for(lambda: p.count(TOPIC) and state(p)[1] == "ok", 5, "ok")
        settle(0.2)
        wait_for(lambda: state(p)[1] == "link_lost", 5, "link_lost")


def test_a_bms_that_never_answers_gives_bms_silent(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        send(p, bms_age=-1.0, uptime=3600)
        wait_for(lambda: p.count(TOPIC) and state(p)[1] == "bms_silent", 5, "bms_silent")


def test_a_node_without_its_files_stops_and_names_the_missing_parameter(ros):
    with pytest.raises(ValueError, match="is not set"):
        PowerHealthNode()
