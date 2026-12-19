"""The wheel angle from speeds and the steering rate, taken from the motors of a board state."""

import math

import pytest
from rover_drive_control.boards.wheel_track import WheelTrack
from rover_msgs.msg import Stm32MotorState

pytestmark = pytest.mark.unit


def motors(speed=0.0, angle=0.0, limit1=0, limit2=0):
    steer = Stm32MotorState(angle=float(angle), current=-0.5, limit1=limit1, limit2=limit2)
    drive = Stm32MotorState(velocity=float(speed), current=1.0)
    return steer, drive


def test_the_speed_is_integrated_and_a_long_gap_is_not():
    track = WheelTrack(max_gap=0.15, rate_window=0.04)
    for i in range(6):
        assert track.take(i * 0.02, *motors(speed=2.0, angle=i * 0.01), ready=True)
    assert track.position == pytest.approx(0.2)
    assert track.angle_rate == pytest.approx(0.5)
    track.take(1.0, *motors(speed=2.0), ready=True)
    assert track.position == pytest.approx(0.2)


def test_a_board_that_is_not_ready_or_unknown_gives_nothing_and_holds():
    track = WheelTrack(max_gap=0.15, rate_window=0.04)
    track.take(0.0, *motors(speed=1.0), ready=True)
    track.take(0.02, *motors(speed=1.0), ready=True)
    for t, args, ready in (
        (0.04, motors(speed=1.0), False),
        (0.06, motors(speed=math.nan, angle=math.nan), True),
    ):
        track.take(t, *args, ready=ready)
        assert track.speed is None and track.angle is None
        assert track.position == pytest.approx(0.02)


def test_a_state_with_the_time_of_the_last_one_only_updates_limits_and_currents():
    track = WheelTrack(max_gap=0.15, rate_window=0.04)
    assert track.take(0.02, *motors(speed=2.0, angle=0.1), ready=True)
    assert track.take(0.04, *motors(speed=2.0, angle=0.2), ready=True)
    assert not track.take(0.04, *motors(speed=9.0, angle=9.0, limit1=1), ready=True)
    assert track.limit1 and not track.limit2
    assert track.speed == 2.0 and track.angle == pytest.approx(0.2)
    assert track.angle_rate == pytest.approx(5.0)  # the repeat did not clear the rate window


def test_a_state_without_a_sample_time_updates_limits_and_currents_only():
    track = WheelTrack(max_gap=0.15, rate_window=0.04)
    assert not track.take(None, *motors(speed=2.0, limit2=1), ready=True)
    assert track.limit2 and track.speed is None and track.sample_time is None
    assert track.drive_current == 1.0 and track.steer_current == -0.5
