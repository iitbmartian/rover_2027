"""Tests for the messages and services of the CAN manager."""

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import BoardHealth, CanHealth, CanTypeStats
from rover_msgs.srv import CanBoards, CanControl

pytestmark = pytest.mark.unit


def test_the_health_states_are_stable():
    states = (BoardHealth.UNKNOWN, BoardHealth.HEALTHY, BoardHealth.LOST, BoardHealth.STOPPED)
    assert states == (0, 1, 3, 4)  # 2 was the heartbeat state, now BoardHeartbeat's
    assert not hasattr(BoardHealth, "UNHEALTHY")


def test_the_board_health_holds_no_heartbeat_fields():
    fields = BoardHealth.get_fields_and_field_types()
    assert "heartbeat_delay" not in fields
    assert "wrong_heartbeats" not in fields


def test_the_service_fields_are_stable():
    assert CanBoards.Request.get_fields_and_field_types() == {
        "boards": "sequence<string>",
        "enable": "boolean",
    }
    assert CanControl.Request.get_fields_and_field_types() == {
        "action": "string",
        "boards": "sequence<string>",
        "bus": "string",
    }
    answer = {"success": "boolean", "message": "string"}
    assert CanBoards.Response.get_fields_and_field_types() == answer
    assert CanControl.Response.get_fields_and_field_types() == answer


def test_round_trip_keeps_the_boards():
    types = [CanTypeStats(name="motor", type=3, frames=7, rate=2.0)]
    board = BoardHealth(name="fr", node_id=1, state=BoardHealth.LOST, types=types)
    health = CanHealth(bus_state="ok", bus_load=0.5, unknown_can_ids=[2047], boards=[board])
    back = deserialize_message(serialize_message(health), CanHealth)
    assert back == health
