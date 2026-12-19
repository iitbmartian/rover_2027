"""Tests for the health readings: the battery, the power box and the computers."""

import math

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import BatteryReadings, ComputerReadings, PowerBoxReadings, PowerBoxStatus

pytestmark = pytest.mark.unit

HEADER = "std_msgs/Header"


def test_the_battery_fields_are_stable():
    assert BatteryReadings.get_fields_and_field_types() == {
        "header": HEADER,
        "voltage": "double",
        "current": "double",
        "soc": "double",
        "remaining_capacity": "double",
        "cycles": "int32",
        "cell_voltages": "sequence<double>",
        "cell_temperatures": "sequence<double>",
        "charge_mos": "int8",
        "discharge_mos": "int8",
        "bms_age": "double",
    }


def test_the_power_box_fields_are_stable():
    assert PowerBoxReadings.get_fields_and_field_types() == {
        "header": HEADER,
        "rail_names": "sequence<string>",
        "rail_voltages": "sequence<double>",
        "rail_currents": "sequence<double>",
        "temperature": "double",
        "humidity": "double",
        "buzzer_alarm": "uint8",
        "sequence": "uint32",
        "uptime": "uint32",
        "wifi_rssi": "int16",
        "link_loss": "double",
    }


def test_the_power_box_status_fields_are_stable():
    assert PowerBoxStatus.get_fields_and_field_types() == {
        "header": HEADER,
        "current": "double",
        "battery_voltage": "double",
        "temperature": "double",
        "humidity": "double",
    }


def test_a_power_box_status_round_trips_with_a_value_that_is_not_known():
    reading = PowerBoxStatus(current=math.nan, battery_voltage=24.6, temperature=27.0)
    back = deserialize_message(serialize_message(reading), PowerBoxStatus)
    assert math.isnan(back.current)
    assert (back.battery_voltage, back.temperature) == (24.6, 27.0)


def test_the_computer_fields_are_stable():
    assert ComputerReadings.get_fields_and_field_types() == {
        "header": HEADER,
        "name": "string",
        "cpu_temperature": "double",
        "temperature_names": "sequence<string>",
        "temperatures": "sequence<double>",
        "cpu_frequency": "double",
        "throttled": "boolean",
        "under_voltage": "boolean",
        "under_voltage_since_boot": "boolean",
        "load_1m": "double",
        "memory_used": "double",
        "disk_used": "double",
        "uptime": "double",
        "voltage_names": "sequence<string>",
        "voltages": "sequence<double>",
    }


def test_the_alarm_codes_are_stable():
    codes = (
        PowerBoxReadings.ALARM_OFF,
        PowerBoxReadings.ALARM_UNDER_VOLTAGE,
        PowerBoxReadings.ALARM_BMS_SILENT,
    )
    assert codes == (0, 1, 2)


def test_a_battery_reading_round_trips_with_a_value_that_is_not_known():
    reading = BatteryReadings(voltage=24.6, current=math.nan, cycles=-1)
    reading.cell_voltages = [4.1, 4.1, 4.1, 4.1, 4.1, 4.1]
    back = deserialize_message(serialize_message(reading), BatteryReadings)
    assert back.voltage == 24.6
    assert math.isnan(back.current)
    assert back.cycles == -1
    assert list(back.cell_voltages) == [4.1] * 6


def test_a_power_box_reading_keeps_its_rails_in_order():
    reading = PowerBoxReadings(rail_names=["battery", "current_sensor"])
    reading.rail_voltages = [24.5, 3.3]
    reading.rail_currents = [math.nan, 12.0]
    back = deserialize_message(serialize_message(reading), PowerBoxReadings)
    assert list(back.rail_names) == ["battery", "current_sensor"]
    assert list(back.rail_voltages) == [24.5, 3.3]
    assert math.isnan(back.rail_currents[0])
    assert back.rail_currents[1] == 12.0


def test_a_computer_reading_keeps_its_temperatures_with_their_names():
    reading = ComputerReadings(name="pi", temperature_names=["cpu-thermal"])
    reading.temperatures = [51.5]
    back = deserialize_message(serialize_message(reading), ComputerReadings)
    assert (back.name, list(back.temperature_names), list(back.temperatures)) == (
        "pi",
        ["cpu-thermal"],
        [51.5],
    )
