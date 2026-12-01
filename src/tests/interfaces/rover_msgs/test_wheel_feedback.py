"""The wheel feedback messages."""

import math

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import WheelFeedback, WheelModuleState

pytestmark = pytest.mark.unit


def test_flag_values_are_stable():
    m = WheelModuleState
    flags = [m.STEER_VALID, m.DRIVE_VALID, m.STEER_NEW, m.DRIVE_NEW]
    flags += [m.HEALTH_REPORTED, m.MAG_OK, m.IMU_OK, m.LIMIT_SWITCH]
    assert flags == [1, 2, 4, 8, 16, 32, 64, 128]


def test_source_values_are_stable():
    f = WheelFeedback
    sources = [f.SOURCE_UNKNOWN, f.SOURCE_MOCK, f.SOURCE_GAZEBO, f.SOURCE_UNITY, f.SOURCE_REAL]
    assert sources == [0, 1, 2, 3, 4]


def test_round_trip_keeps_values_and_nan():
    module = WheelModuleState(wheel="br", seq=7, flags=5, steer_position=0.5)
    module.drive_velocity = math.nan
    sent = WheelFeedback(source=WheelFeedback.SOURCE_REAL, seq=3, modules=[module])
    got = deserialize_message(serialize_message(sent), WheelFeedback)
    assert (got.source, got.seq, got.modules[0].wheel, got.modules[0].flags) == (4, 3, "br", 5)
    assert got.modules[0].steer_position == 0.5
    assert math.isnan(got.modules[0].drive_velocity)
