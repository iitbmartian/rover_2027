"""The bridge connects to the power box, publishes its lines as two readings, refuses a bad one."""

import math

import pytest
from rclpy.qos import qos_profile_sensor_data
from rover_fakes.power_box.box_server import BoxServer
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


def bridge(server, *extra):
    """A bridge that connects to `server`, with quick retries so a test need not wait."""
    url = f"ws://127.0.0.1:{server.port}/power_box"
    args = FILES.arguments("power_box_bridge")
    args += ["-p", f"url:={url}", "-p", "reconnect_first:=0.2", "-p", "reconnect_max:=0.5", *extra]
    return PowerBoxBridgeNode(cli_args=args)


def box():
    server = BoxServer("127.0.0.1", 0, "/power_box")
    server.start()
    return server


def listener():
    probe = Probe("health_probe")
    # the bridge publishes best effort, which a reliable subscription never matches
    probe.listen("health/battery", BatteryReadings, qos_profile_sensor_data)
    probe.listen("health/power_box", PowerBoxReadings, qos_profile_sensor_data)
    return probe


def send_until(server, data, condition, what):
    """Send data until condition holds: a line sent before the bridge connected is lost, as on the
    real box, and a repeated sequence counts for nothing in the link loss."""

    def sent_and_seen():
        server.send(data)
        return condition()

    wait_for(sent_and_seen, 5, what, interval=0.2)


def test_a_line_over_the_websocket_is_published_as_both_readings(ros):
    server = box()
    probe, node = listener(), bridge(server)
    try:
        with ros.running(probe, node):
            send_until(
                server,
                encoder().line(VALUES),
                lambda: probe.count("health/battery") and probe.count("health/power_box"),
                "both",
            )
            battery = probe.messages("health/battery")[-1]
            box_reading = probe.messages("health/power_box")[-1]
    finally:
        server.stop()
    assert battery.voltage == pytest.approx(24.7)
    assert battery.soc == pytest.approx(0.875)
    assert list(battery.cell_voltages) == pytest.approx([4.1] * 6)
    assert list(box_reading.rail_names) == ["battery", "current_sensor"]
    assert box_reading.rail_voltages[0] == pytest.approx(24.6)
    assert math.isnan(box_reading.rail_currents[0])
    assert box_reading.rail_currents[1] == pytest.approx(10.0)  # |2.83 - 2.5| / 0.033
    assert (box_reading.buzzer_alarm, box_reading.sequence, box_reading.wifi_rssi) == (1, 5, -61)


def test_a_bad_checksum_publishes_nothing_and_is_counted(ros):
    server = box()
    probe, node = listener(), bridge(server)
    line = bytearray(encoder().line(VALUES))
    line[5] ^= 0x01  # one character of the data changes, the checksum stays
    try:
        with ros.running(probe, node):
            wait_for(lambda: server.clients, 5, "the connection")  # else the line goes to nobody
            server.send(bytes(line))
            wait_for(lambda: node.refused == 1, 5, "the refusal")
            settle(0.3)
            assert probe.count("health/battery") == 0 and probe.count("health/power_box") == 0
    finally:
        server.stop()


def test_a_mosfet_state_out_of_range_is_refused_and_the_bridge_keeps_running(ros):
    server = box()
    probe, node = listener(), bridge(server)
    try:
        with ros.running(probe, node):
            wait_for(lambda: server.clients, 5, "the connection")  # else the line goes to nobody
            server.send(encoder().line({**VALUES, "charge_mos": 300}))
            wait_for(lambda: node.refused == 1, 5, "the refusal")
            send_until(
                server, encoder().line(VALUES), lambda: probe.count("health/battery"), "a good line"
            )
    finally:
        server.stop()


def test_a_gap_in_the_sequence_shows_as_link_loss(ros):
    server = box()
    probe, node = listener(), bridge(server)
    try:
        with ros.running(probe, node):
            for sequence in (1, 2, 5):
                send_until(
                    server,
                    encoder().line({**VALUES, "sequence": sequence}),
                    lambda s=sequence: (
                        probe.messages("health/power_box")[-1:]
                        and probe.messages("health/power_box")[-1].sequence == s
                    ),
                    f"packet {sequence}",
                )
            assert probe.messages("health/power_box")[-1].link_loss == pytest.approx(2 / 5)
    finally:
        server.stop()


def test_the_bridge_connects_again_after_the_box_stops_and_starts(ros):
    server = box()
    probe, node = listener(), bridge(server)
    try:
        with ros.running(probe, node):
            wait_for(lambda: node.box_link.connected, 5, "the first connection")
            server.stop()
            wait_for(lambda: not node.box_link.connected, 5, "the drop")
            server.start()  # the same port again
            send_until(
                server, encoder().line(VALUES), lambda: probe.count("health/battery"), "a reading"
            )
            assert node.box_link.connected
    finally:
        server.stop()


def test_a_box_that_is_not_there_publishes_nothing_and_the_bridge_keeps_trying(ros):
    server = box()
    server.stop()  # the port is closed
    probe, node = listener(), bridge(server)
    with ros.running(probe, node):
        settle(1.0)
        assert not node.box_link.connected
        assert probe.count("health/battery") == 0
        assert node.box_link.last_error


def test_a_node_without_its_files_stops_and_names_the_missing_parameter(ros):
    with pytest.raises(ValueError, match="is not set"):
        PowerBoxBridgeNode()
