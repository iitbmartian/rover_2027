"""Tests for the statistics messages of the CAN driver. Expected values are literals."""

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import CanBoardStats, CanBusStats

pytestmark = pytest.mark.unit

BOARD_COUNTS = [
    "rx_frames",
    "sent",
    "replaced",
    "refused_wrong_node",
    "refused_not_in_class",
    "refused_wrong_length",
    "refused_stopped",
    "refused_queue_full",
    "safe_frames",
    "heartbeats",
]
BUS_COUNTS = [
    "received",
    "sent",
    "send_failed",
    "refused",
    "replaced",
    "reconnects",
    "kernel_dropped",
    "adapter_lost",
    "error_frames",
]
BUS_TIMES = [
    "rx_publish_us_p50",
    "rx_publish_us_p99",
    "rx_publish_us_max",
    "rx_gap_us_p99",
    "tx_latency_us_p50",
    "tx_latency_us_p99",
    "tx_latency_us_max",
    "queue_wait_us_p99",
]


def test_the_board_fields_are_stable():
    assert CanBoardStats.get_fields_and_field_types() == {
        "name": "string",
        "node_id": "uint16",
        **dict.fromkeys(BOARD_COUNTS, "uint64"),
    }


def test_the_bus_fields_are_stable():
    assert CanBusStats.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "bus": "string",
        "connected": "boolean",
        "bus_off": "boolean",
        "error_level": "uint8",
        **dict.fromkeys(BUS_COUNTS, "uint64"),
        **dict.fromkeys(BUS_TIMES, "uint32"),
        "boards": "sequence<rover_msgs/CanBoardStats>",
    }


def test_round_trip_keeps_the_boards():
    board = CanBoardStats(name="fr", node_id=1, rx_frames=5, refused_wrong_length=2)
    stats = CanBusStats(bus="can0", connected=True, received=9, boards=[board])
    assert deserialize_message(serialize_message(stats), CanBusStats) == stats
