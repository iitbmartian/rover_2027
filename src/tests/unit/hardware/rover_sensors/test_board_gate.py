"""A wheel's data counts only while its board is healthy in a fresh report of some bus."""

import pytest
from rover_msgs.msg import BoardHealth
from rover_sensors.stm32_blackpill.board_gate import BoardGate

pytestmark = pytest.mark.unit


def healthy(*names):
    return [BoardHealth(name=n, state=BoardHealth.HEALTHY) for n in names]


def test_closed_until_a_report_names_the_wheel_healthy():
    gate = BoardGate(required=True, timeout=2.0)
    assert not gate.open("fl", 0.0)
    gate.take([*healthy("fl"), BoardHealth(name="fr", state=BoardHealth.LOST)], 1.0)
    assert gate.open("fl", 1.0)
    assert not gate.open("fr", 1.0)


def test_a_report_counts_from_its_arrival_to_the_timeout():
    gate = BoardGate(required=True, timeout=2.0)
    gate.take(healthy("fl"), 1.0)
    assert gate.open("fl", 3.0)
    assert not gate.open("fl", 3.01)
    assert not gate.open("fl", 0.9)  # the clock jumped back


def test_each_bus_keeps_its_own_report():
    gate = BoardGate(required=True, timeout=2.0)
    gate.take(healthy("fl"), 1.0, "can/can0/health")
    gate.take(healthy("br"), 2.0, "can/can1/health")
    assert gate.open("fl", 2.0) and gate.open("br", 2.0)
    gate.take([], 2.5, "can/can0/health")  # replaces only that bus
    assert not gate.open("fl", 2.5)
    assert gate.open("br", 2.5)


def test_not_required_lets_every_wheel_through():
    assert BoardGate(required=False, timeout=2.0).open("fl", 0.0)
