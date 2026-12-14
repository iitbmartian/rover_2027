"""The packet to readings mapping: rails, the current of the sensor rail, BMS values."""

import math

import pytest
from packet_support import line, numbers, settings
from rover_health.power_box.current_sensor import CurrentSensor, CurrentSensorSettings
from rover_health.power_box.mapping import PacketMapper, RailSettings
from rover_health.power_box.packet import PacketDecoder

pytestmark = pytest.mark.unit


def mapper(rails=None):
    rails = rails or RailSettings(
        names=("battery", "current_sensor"),
        voltage_fields=("battery_volts", "current_sensor_volts"),
        current_rail="current_sensor",
        current_field="current_sensor_volts",
    )
    sensor = CurrentSensor(CurrentSensorSettings(zero_volts=2.5, sensitivity=0.033))
    return PacketMapper(rails, sensor)


def packet(**changes):
    return PacketDecoder(settings()).decode(line(f"PB1,{numbers(**changes)}"))


def test_the_rails_keep_their_order_and_only_the_sensor_rail_has_a_current():
    box = mapper().power_box(packet(current_sensor_volts=2.83), link_loss=0.0)
    assert box.rail_names == ("battery", "current_sensor")
    assert box.rail_voltages == (24.6, 2.83)
    assert math.isnan(box.rail_currents[0])
    assert box.rail_currents[1] == pytest.approx(10.0)


def test_the_box_values_are_copied_and_the_link_loss_is_added():
    box = mapper().power_box(packet(), link_loss=0.25)
    assert (box.temperature, box.humidity) == (27.0, 55.0)
    assert (box.buzzer_alarm, box.sequence, box.uptime, box.wifi_rssi) == (0, 42, 3600, -61)
    assert box.link_loss == 0.25


def test_an_rssi_is_clamped_to_the_message_range():
    # sequence and uptime outside uint32 never get here: the decoder refuses them
    assert mapper().power_box(packet(wifi_rssi=-99999), link_loss=0.0).wifi_rssi == -32768
    assert mapper().power_box(packet(wifi_rssi=99999), link_loss=0.0).wifi_rssi == 32767


def test_the_battery_values_come_from_the_bms_fields():
    battery = mapper().battery(packet())
    assert (battery.voltage, battery.current) == (24.7, 3.2)
    assert battery.soc == pytest.approx(0.875)
    assert (battery.remaining_capacity, battery.cycles) == (17.5, 12)
    assert battery.cell_voltages == (4.11, 4.12, 4.10, 4.11, 4.12, 4.11)
    assert battery.cell_temperatures == (31.0, 29.0)
    assert (battery.charge_mos, battery.discharge_mos, battery.bms_age) == (1, 1, 0.4)


def test_a_bms_that_never_answered_keeps_nan_and_minus_one():
    battery = mapper().battery(
        packet(pack_voltage="nan", cycles=-1, bms_age=-1, charge_mos=-1, discharge_mos=-1)
    )
    assert math.isnan(battery.voltage)
    assert (battery.cycles, battery.bms_age, battery.charge_mos) == (-1, -1.0, -1)


def test_rails_with_unequal_lists_are_refused():
    with pytest.raises(ValueError, match="same length"):
        RailSettings(("a", "b"), ("x",), "a", "x")


def test_a_current_rail_that_is_not_a_rail_is_refused():
    with pytest.raises(ValueError, match="current_rail"):
        RailSettings(("a",), ("x",), "b", "x")


def test_a_rail_field_that_the_packet_lacks_is_refused_when_mapping():
    rails = RailSettings(("a",), ("no_such_field",), "a", "no_such_field")
    with pytest.raises(KeyError):
        mapper(rails).power_box(packet(), link_loss=0.0)
