"""The packet to reading mapping: rails, the sensor current and the four published values."""

import math

import pytest
from packet_support import line, numbers, settings
from rover_health.power_box.current_sensor import CurrentSensor, CurrentSensorSettings
from rover_health.power_box.mapping import PacketMapper, RailSettings
from rover_health.power_box.moving_average import MovingAverage
from rover_health.power_box.packet import PacketDecoder

pytestmark = pytest.mark.unit


def mapper(rails=None, current_count=1, battery_count=1):
    rails = rails or RailSettings(
        names=("battery", "current_sensor"),
        voltage_fields=("battery_volts", "current_sensor_volts"),
        current_rail="current_sensor",
        current_field="current_sensor_volts",
        battery_rail="battery",
    )
    sensor = CurrentSensor(CurrentSensorSettings(zero_volts=2.5, sensitivity=0.033))
    return PacketMapper(rails, sensor, MovingAverage(current_count), MovingAverage(battery_count))


def packet(**changes):
    return PacketDecoder(settings()).decode(line(f"PB2,{numbers(**changes)}"))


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


def test_the_published_values_are_the_sensor_current_and_the_battery_voltage():
    box = mapper().power_box(packet(current_sensor_volts=2.83), link_loss=0.0)
    assert box.current == pytest.approx(10.0)
    assert box.battery_voltage == 24.6


def test_a_battery_voltage_that_is_not_known_stays_nan():
    box = mapper().power_box(packet(battery_volts="nan"), link_loss=0.0)
    assert math.isnan(box.battery_voltage)


def test_rails_with_unequal_lists_are_refused():
    with pytest.raises(ValueError, match="same length"):
        RailSettings(("a", "b"), ("x",), "a", "x", "a")


def test_a_current_rail_that_is_not_a_rail_is_refused():
    with pytest.raises(ValueError, match="current_rail"):
        RailSettings(("a",), ("x",), "b", "x", "a")


def test_a_battery_rail_that_is_not_a_rail_is_refused():
    with pytest.raises(ValueError, match="battery_rail"):
        RailSettings(("a",), ("x",), "a", "x", "b")


def test_a_rail_field_that_the_packet_lacks_is_refused_when_mapping():
    rails = RailSettings(("a",), ("no_such_field",), "a", "no_such_field", "a")
    with pytest.raises(KeyError):
        mapper(rails).power_box(packet(), link_loss=0.0)


def test_the_sensor_volts_are_averaged_before_the_current_so_noise_at_zero_gives_zero_amps():
    box_mapper = mapper(current_count=4)
    for volts in (2.51, 2.49, 2.51, 2.49):
        box = box_mapper.power_box(packet(current_sensor_volts=volts), link_loss=0.0)
    assert box.current == pytest.approx(0.0, abs=1e-9)  # averaging amps would give about 0.3 A


def test_the_current_follows_a_step_after_the_count_of_packets():
    box_mapper = mapper(current_count=2)
    currents = [
        box_mapper.power_box(packet(current_sensor_volts=volts), link_loss=0.0).current
        for volts in (2.5, 2.83, 2.83)
    ]
    assert currents == pytest.approx([0.0, 5.0, 10.0])


def test_the_battery_voltage_is_averaged_over_its_own_count():
    box_mapper = mapper(battery_count=2)
    voltages = [
        box_mapper.power_box(packet(battery_volts=volts), link_loss=0.0).battery_voltage
        for volts in (24.0, 25.0, 26.0)
    ]
    assert voltages == pytest.approx([24.0, 24.5, 25.5])


def test_the_logged_rails_carry_the_smoothed_values_not_the_raw_ones():
    box_mapper = mapper(current_count=2, battery_count=2)
    box_mapper.power_box(packet(battery_volts=24.0, current_sensor_volts=2.5), link_loss=0.0)
    box = box_mapper.power_box(packet(battery_volts=25.0, current_sensor_volts=2.83), link_loss=0.0)
    assert box.rail_voltages == pytest.approx((24.5, 2.665))
    assert box.rail_currents[1] == pytest.approx(5.0)
