"""Tests for the health readings: the power box and the computers."""

import math

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import ComputerReadings, PowerBoxStatus

pytestmark = pytest.mark.unit

HEADER = "std_msgs/Header"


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


def test_a_computer_reading_keeps_its_temperatures_with_their_names():
    reading = ComputerReadings(name="pi", temperature_names=["cpu-thermal"])
    reading.temperatures = [51.5]
    back = deserialize_message(serialize_message(reading), ComputerReadings)
    assert (back.name, list(back.temperature_names), list(back.temperatures)) == (
        "pi",
        ["cpu-thermal"],
        [51.5],
    )
