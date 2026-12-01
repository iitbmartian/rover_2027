"""Tests for the CanFrame message. Expected values are literals, hand-checked."""

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import CanFrame

pytestmark = pytest.mark.unit


def test_field_names_and_types_are_stable():
    assert CanFrame.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "node_id": "uint8",
        "type": "uint8",
        "length": "uint8",
        "data": "uint8[8]",
    }


def test_a_default_frame_is_empty():
    m = CanFrame()
    assert (m.node_id, m.type, m.length) == (0, 0, 0)
    assert list(m.data) == [0] * 8


def test_round_trip_keeps_values():
    m = CanFrame(node_id=255, type=31, length=8, data=[0, 1, 2, 3, 4, 5, 254, 255])
    m.header.stamp.sec = 7
    m.header.stamp.nanosec = 9
    r = deserialize_message(serialize_message(m), CanFrame)
    assert (r.node_id, r.type, r.length) == (255, 31, 8)
    assert list(r.data) == [0, 1, 2, 3, 4, 5, 254, 255]
    assert (r.header.stamp.sec, r.header.stamp.nanosec) == (7, 9)
