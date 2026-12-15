"""The bridge turns a UDP packet of the power box into the two readings, and refuses a bad one."""

import math
import socket

import pytest
from rclpy.qos import qos_profile_sensor_data
from rover_fakes.power_box.packet_encoder import PacketEncoder
from rover_health.power_box.power_box_bridge_node import PowerBoxBridgeNode
from rover_health.settings import PackageFiles
from rover_msgs.msg import BatteryReadings, PowerBoxReadings
from rover_test_utils import Probe, settle, wait_for, yaml_parameters

pytestmark = pytest.mark.ros

FILES = PackageFiles()
LAYOUT = yaml_parameters(FILES.parameters("power_box_bridge")[0], "power_box_bridge")
VALUES = {
    "sequence": 5, "uptime": 3600, "wifi_rssi": -61, "buzzer_alarm": 1, "bms_age": 0.4,
    "current_sensor_volts": 2.83, "battery_volts": 24.6, "box_temperature": 27.0,
    "box_humidity": 55.0, "pack_voltage": 24.7, "pack_current": 3.2, "soc": 0.875,
    "remaining_capacity": 17.5, "cycles": 12, "charge_mos": 1, "discharge_mos": 1,
    "bms_temperature_max": 31.0, "bms_temperature_min": 29.0,
    **{f"cell_voltage_{n}": 4.1 for n in range(1, 7)},
}  # fmt: skip


def encoder():
    return PacketEncoder(
        LAYOUT["packet_prefix"], LAYOUT["packet_version"], LAYOUT["field_names"],
        LAYOUT["field_kinds"], LAYOUT["field_scales"],
    )  # fmt: skip


def bridge(*extra):
    args = FILES.arguments("power_box_bridge")
    args += ["-p", "udp_port:=0", "-p", "bind_address:=127.0.0.1", *extra]
    return PowerBoxBridgeNode(cli_args=args)


def listener():
    probe = Probe("health_probe")
    # the bridge publishes best effort, which a reliable subscription never matches
    probe.listen("health/battery", BatteryReadings, qos_profile_sensor_data)
    probe.listen("health/power_box", PowerBoxReadings, qos_profile_sensor_data)
    return probe


def send(node, data):
    port = node.socket.getsockname()[1]
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.sendto(data, ("127.0.0.1", port))


def send_until(node, data, condition, what):
    """Send data until condition holds: a reading published before the probe matched the publisher
    is lost, and a repeated sequence counts for nothing in the link loss."""

    def sent_and_seen():
        send(node, data)
        return condition()

    wait_for(sent_and_seen, 5, what, interval=0.2)


def test_a_packet_over_udp_is_published_as_both_readings(ros):
    probe, node = listener(), bridge()
    with ros.running(probe, node):
        send_until(
            node,
            encoder().line(VALUES),
            lambda: probe.count("health/battery") and probe.count("health/power_box"),
            "both",
        )
        battery, box = probe.messages("health/battery")[-1], probe.messages("health/power_box")[-1]
    assert battery.voltage == pytest.approx(24.7)
    assert battery.soc == pytest.approx(0.875)
    assert list(battery.cell_voltages) == pytest.approx([4.1] * 6)
    assert list(box.rail_names) == ["battery", "current_sensor"]
    assert box.rail_voltages[0] == pytest.approx(24.6)
    assert math.isnan(box.rail_currents[0])
    assert box.rail_currents[1] == pytest.approx(10.0)  # |2.83 - 2.5| / 0.033
    assert (box.buzzer_alarm, box.sequence, box.wifi_rssi) == (1, 5, -61)


def test_a_bad_checksum_publishes_nothing_and_is_counted(ros):
    probe, node = listener(), bridge()
    line = bytearray(encoder().line(VALUES))
    line[5] ^= 0x01  # one character of the data changes, the checksum stays
    with ros.running(probe, node):
        send(node, bytes(line))
        wait_for(lambda: node.refused == 1, 5, "the refusal")
        settle(0.3)
        assert probe.count("health/battery") == 0 and probe.count("health/power_box") == 0


def test_a_packet_from_another_address_than_the_power_box_is_refused(ros):
    probe, node = listener(), bridge("-p", "sender_address:=127.0.0.2")
    with ros.running(probe, node):
        send(node, encoder().line(VALUES))  # from 127.0.0.1
        wait_for(lambda: node.refused == 1, 5, "the refusal")
        settle(0.3)
        assert probe.count("health/battery") == 0 and probe.count("health/power_box") == 0


def test_a_mosfet_state_out_of_range_is_refused_and_the_bridge_keeps_running(ros):
    probe, node = listener(), bridge()
    with ros.running(probe, node):
        send(node, encoder().line({**VALUES, "charge_mos": 300}))
        wait_for(lambda: node.refused == 1, 5, "the refusal")
        send_until(
            node, encoder().line(VALUES), lambda: probe.count("health/battery"), "the good packet"
        )


def test_a_gap_in_the_sequence_shows_as_link_loss(ros):
    probe, node = listener(), bridge()
    with ros.running(probe, node):
        for sequence in (1, 2, 5):
            send_until(
                node,
                encoder().line({**VALUES, "sequence": sequence}),
                lambda s=sequence: (
                    probe.messages("health/power_box")[-1:]
                    and probe.messages("health/power_box")[-1].sequence == s
                ),
                f"packet {sequence}",
            )
        assert probe.messages("health/power_box")[-1].link_loss == pytest.approx(2 / 5)


def test_a_node_without_its_files_stops_and_names_the_missing_parameter(ros):
    with pytest.raises(ValueError, match="is not set"):
        PowerBoxBridgeNode()
