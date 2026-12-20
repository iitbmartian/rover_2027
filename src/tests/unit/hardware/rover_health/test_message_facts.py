"""The computer reading becomes the facts the rules judge. Any object with the fields will do."""

from types import SimpleNamespace

import pytest
from rover_health.managers.message_facts import MessageFacts

pytestmark = pytest.mark.unit


def test_a_computer_message_becomes_a_reading_with_real_booleans():
    message = SimpleNamespace(
        cpu_temperature=51.5, throttled=1, under_voltage=0, under_voltage_since_boot=1,
        load_1m=0.5, memory_used=0.25, disk_used=0.4, uptime=100.0,
    )  # fmt: skip
    reading = MessageFacts.computer(message)
    assert (reading.throttled, reading.under_voltage, reading.under_voltage_since_boot) == (
        True, False, True,
    )  # fmt: skip
