"""The reading messages become the facts the rules judge. Any object with the fields will do."""

from types import SimpleNamespace

import pytest
from rover_health.managers.message_facts import MessageFacts

pytestmark = pytest.mark.unit


def test_a_battery_message_becomes_battery_facts_with_the_arrays_as_tuples():
    message = SimpleNamespace(
        voltage=24.6, current=3.2, soc=0.8, cell_voltages=[4.1, 4.2],
        cell_temperatures=[31.0, 29.0], charge_mos=1, discharge_mos=0, bms_age=0.4,
    )  # fmt: skip
    facts = MessageFacts.battery(message)
    assert (facts.voltage, facts.soc, facts.discharge_mos, facts.bms_age) == (24.6, 0.8, 0, 0.4)
    assert facts.cell_voltages == (4.1, 4.2)
    assert facts.cell_temperatures == (31.0, 29.0)


def test_a_power_box_message_becomes_box_facts():
    message = SimpleNamespace(
        temperature=27.0, humidity=55.0, uptime=3600, buzzer_alarm=2, wifi_rssi=-61, link_loss=0.1
    )
    facts = MessageFacts.box(message)
    assert (facts.uptime, facts.buzzer_alarm, facts.wifi_rssi) == (3600.0, 2, -61)


def test_a_computer_message_becomes_a_reading_with_real_booleans():
    message = SimpleNamespace(
        cpu_temperature=51.5, throttled=1, under_voltage=0, under_voltage_since_boot=1,
        load_1m=0.5, memory_used=0.25, disk_used=0.4, uptime=100.0,
    )  # fmt: skip
    reading = MessageFacts.computer(message)
    assert (reading.throttled, reading.under_voltage, reading.under_voltage_since_boot) == (
        True, False, True,
    )  # fmt: skip
