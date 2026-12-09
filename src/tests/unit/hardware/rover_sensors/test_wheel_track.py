"""The wheel angle from speeds and the steering rate."""

import math

import pytest
from rover_msgs.msg import WheelBoardState
from rover_sensors.stm32_blackpill.wheel_track import WheelTrack

pytestmark = pytest.mark.unit


def state(speed=0.0, angle=0.0, flags=WheelBoardState.READY):
    return WheelBoardState(drive_velocity=float(speed), steer_angle=float(angle), flags=flags)


def test_the_speed_is_integrated_and_a_long_gap_is_not():
    track = WheelTrack(max_gap=0.15, rate_window=0.04)
    for i in range(6):
        track.take(i * 0.02, state(speed=2.0, angle=i * 0.01))
    assert track.position == pytest.approx(0.2)
    assert track.angle_rate == pytest.approx(0.5)
    track.take(1.0, state(speed=2.0))
    assert track.position == pytest.approx(0.2)


def test_a_board_that_is_not_ready_or_unknown_gives_nothing_and_holds():
    track = WheelTrack(max_gap=0.15, rate_window=0.04)
    track.take(0.0, state(speed=1.0))
    track.take(0.02, state(speed=1.0))
    for msg in (state(speed=1.0, flags=0), state(speed=math.nan, angle=math.nan)):
        track.take(0.04, msg)
        assert track.speed is None and track.angle is None
        assert track.position == pytest.approx(0.02)
