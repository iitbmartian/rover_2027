"""The line that computer_monitor writes to the ROS log."""

import math

import pytest
from rover_health.computer.log_line import LogLine
from rover_health.computer.probes import ComputerSample, ThrottleFlags

pytestmark = pytest.mark.unit


def sample(**changes):
    values = {
        "cpu_temperature": 51.5,
        "temperature_names": ("cpu-thermal",),
        "temperatures": (51.5,),
        "cpu_frequency": 2400.0,
        "load_1m": 0.52,
        "memory_used": 0.25,
        "disk_used": 0.4,
        "uptime": 100.0,
        "throttle": ThrottleFlags(False, False, False, False),
        "voltage_names": ("EXT5V_V",),
        "voltages": (5.06654,),
    }
    values.update(changes)
    return ComputerSample(**values)


def test_the_line_names_the_computer_the_temperature_and_the_supply_voltage():
    text = LogLine.of("pi", sample())
    assert text.startswith("pi: ")
    assert "cpu 51.5 C" in text
    assert "EXT5V_V 5.07 V" in text


def test_the_line_says_when_the_computer_throttles_or_has_an_under_voltage():
    text = LogLine.of("pi", sample(throttle=ThrottleFlags(True, True, True, False)))
    assert "under-voltage now" in text and "throttled now" in text
    assert "under-voltage since boot" in text


def test_the_line_says_ok_when_no_flag_is_set():
    assert "power ok" in LogLine.of("pi", sample())


def test_a_computer_without_the_flags_does_not_claim_power_ok():
    assert "power ok" not in LogLine.of("nuc", sample(throttle=None))


def test_a_missing_value_is_written_as_n_a():
    text = LogLine.of("nuc", sample(cpu_temperature=math.nan, voltage_names=(), voltages=()))
    assert "cpu n/a" in text
    assert "V" not in text.split("cpu n/a", 1)[1].replace("under-voltage", "")
