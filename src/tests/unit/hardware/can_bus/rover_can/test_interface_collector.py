"""InterfaceCollector: the kernel's view of one CAN interface, and whether it matches configs/."""

import json

import pytest
from fake_machine import FakeRunner, ip_output
from rover_can_supervisor.collectors.interface import InterfaceCollector, InterfaceExpectation

pytestmark = pytest.mark.unit

EXPECTED = InterfaceExpectation(interface="can0", bitrate=500000, txqueuelen=4, restart_ms=100)
IP = "ip -json -details -statistics link show can0"
TC = "tc -json -statistics qdisc show dev can0"
SETUP = "sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh"


def collect(ip=None, **answers):
    table = {IP: (0, ip if ip is not None else ip_output()), **answers}
    return InterfaceCollector(EXPECTED, FakeRunner(table), SETUP, 3.0).collect()


def test_a_matching_interface_is_ok_and_shows_its_numbers():
    report = collect(ip_output(bus_error=3, error_warning=1))
    assert report.level == "ok"
    assert report.values["iface_state"] == "ERROR-ACTIVE"
    assert report.values["iface_bitrate"] == "500000"
    assert report.values["iface_sample_point"] == "0.875"
    assert report.values["iface_restart_ms"] == "100"
    assert report.values["iface_bus_error"] == "3"
    assert report.values["iface_error_warning"] == "1"
    assert report.values["iface_rx_packets"] == "125"
    assert report.values["iface_rx_dropped"] == "2"
    assert report.values["iface_tx_packets"] == "100"
    assert report.values["iface_berr_tx"] == "0"


def test_the_qdisc_drops_come_from_tc_when_it_answers():
    tc = json.dumps([{"kind": "pfifo_fast", "drops": 7}])
    assert collect(**{TC: (0, tc)}).values["iface_qdisc_drops"] == "7"


def test_a_bitrate_that_differs_from_configs_names_the_fix():
    report = collect(ip_output(bitrate=250000))
    assert report.level == "warn"
    assert report.text == f"can0 bitrate is 250000, configs say 500000: run {SETUP}"


def test_a_short_txqueuelen_and_restart_ms_are_found_too():
    report = collect(ip_output(txqlen=1000, restart_ms=0))
    assert report.level == "warn"
    assert "txqueuelen is 1000, configs say 4" in report.text
    assert "restart_ms is 0, configs say 100" in report.text
    assert report.text.count(SETUP) == 1


def test_an_interface_that_is_down_is_a_warning_with_the_fix():
    report = collect(ip_output(flags=("NOARP",)))
    assert report.level == "warn"
    assert report.text == f"can0 is down: run {SETUP}"


@pytest.mark.parametrize(
    ("state", "level"),
    [
        ("ERROR-ACTIVE", "ok"),
        ("ERROR-WARNING", "warn"),
        ("ERROR-PASSIVE", "warn"),
        ("BUS-OFF", "error"),
        ("STOPPED", "warn"),
    ],
)
def test_can_states(state, level):
    report = collect(ip_output(state=state))
    assert report.level == level
    if level != "ok":
        assert state in report.text


def test_a_rising_bus_off_count_is_named():
    collector = InterfaceCollector(
        EXPECTED, FakeRunner({IP: (0, ip_output(bus_off=1))}), SETUP, 3.0
    )
    assert collector.collect().level == "ok"  # the first reading is the starting point
    collector = InterfaceCollector(
        EXPECTED, FakeRunner({IP: (0, ip_output(bus_off=1))}), SETUP, 3.0
    )
    collector.collect()
    collector._runner.answers[IP] = (0, ip_output(bus_off=3))
    report = collector.collect()
    assert report.level == "warn"
    assert report.text == "can0 went bus off 2 times since the last look"


def test_no_ip_command_is_not_available_not_a_problem():
    report = InterfaceCollector(EXPECTED, FakeRunner(), SETUP, 3.0).collect()
    assert report.level == "ok"
    assert report.values == {"iface": "n/a (ip is not installed)"}


def test_a_missing_interface_is_not_available():
    report = collect(ip="", **{IP: (1, 'Device "can0" does not exist.')})
    assert report.level == "ok"
    assert report.values == {"iface": "n/a (interface can0 does not exist on this machine)"}


def test_output_that_is_not_json_is_not_available():
    report = collect(ip="not json")
    assert report.values == {"iface": "n/a (ip printed something this collector cannot read)"}
