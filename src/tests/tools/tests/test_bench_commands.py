"""The bench window's command rules: duty runs and wheel setpoints. No ROS."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from bench.bench_commands import (
    DutyLimits,
    DutySchedule,
    SetpointBook,
    SetpointLimits,
)

pytestmark = pytest.mark.unit

LIMITS = DutyLimits(max_duty=0.4, steer_seconds=5.0, drive_seconds=600.0, zero_frames=3)


@pytest.fixture
def duty():
    return DutySchedule(LIMITS)


def test_a_drive_run_sends_its_duty_until_its_time_is_up_then_zeros(duty):
    duty.start("br", drive=0.3, steer=0.0, seconds=2.0, now=10.0)
    assert duty.tick(11.0) == {"br": (0.3, 0.0)}
    assert duty.tick(12.5) == {"br": (0.0, 0.0)}
    assert duty.tick(12.6) == {"br": (0.0, 0.0)}
    assert duty.tick(12.7) == {"br": (0.0, 0.0)}
    assert duty.tick(12.8) == {}  # the zero tail is over: the topic is left alone


def test_both_motors_run_together(duty):
    duty.start("fl", drive=-0.2, steer=0.1, seconds=1.0, now=0.0)
    assert duty.tick(0.5) == {"fl": (-0.2, 0.1)}


def test_wheels_run_on_their_own(duty):
    duty.start("fl", drive=0.2, steer=0.0, seconds=1.0, now=0.0)
    duty.start("br", drive=0.0, steer=0.2, seconds=3.0, now=0.0)
    assert duty.tick(2.0) == {"fl": (0.0, 0.0), "br": (0.0, 0.2)}


def test_stop_sends_zeros_at_once(duty):
    duty.start("br", drive=0.3, steer=0.0, seconds=60.0, now=0.0)
    duty.stop("br")
    assert duty.tick(0.1) == {"br": (0.0, 0.0)}
    assert not duty.running("br")


def test_stop_all_stops_every_wheel(duty):
    for wheel in ("fl", "br"):
        duty.start(wheel, drive=0.3, steer=0.0, seconds=60.0, now=0.0)
    duty.stop_all()
    assert duty.tick(0.1) == {"fl": (0.0, 0.0), "br": (0.0, 0.0)}


@pytest.mark.parametrize(
    ("drive", "steer", "seconds", "reason"),
    [
        (0.5, 0.0, 1.0, "at most 0.4"),
        (0.0, -0.41, 1.0, "at most 0.4"),
        (0.0, 0.0, 1.0, "both duties are 0"),
        (0.2, 0.0, 0.0, "above 0"),
        (0.2, 0.0, 601.0, "600 s"),
        (0.2, 0.1, 6.0, "5 s"),
        (0.0, 0.1, 6.0, "5 s"),
        (math.nan, 0.0, 1.0, "not a number"),
    ],
)
def test_a_run_beyond_the_limits_is_refused_with_the_reason(duty, drive, steer, seconds, reason):
    with pytest.raises(ValueError, match=reason):
        duty.start("br", drive=drive, steer=steer, seconds=seconds, now=0.0)
    assert duty.tick(0.0) == {}


def test_a_long_drive_only_run_is_allowed(duty):
    duty.start("br", drive=0.4, steer=0.0, seconds=300.0, now=0.0)
    assert duty.tick(299.0) == {"br": (0.4, 0.0)}


SET = SetpointLimits(steer_limit=math.radians(90), max_wheel_speed=4.0)


@pytest.fixture
def setpoints():
    return SetpointBook(SET)


def test_an_angle_and_a_speed_go_out_as_the_wheel_joints(setpoints):
    setpoints.set("br", angle=0.5, speed=2.0, measured_angle=0.0)
    names, position, velocity = setpoints.message()
    assert names == ["br_steer", "br_drive"]
    assert position[0] == 0.5
    assert velocity == [0.0, 2.0]


def test_a_speed_alone_holds_the_wheel_at_its_measured_angle(setpoints):
    setpoints.set("br", angle=None, speed=1.0, measured_angle=-0.3)
    assert setpoints.get("br").angle == -0.3


def test_an_angle_alone_has_zero_speed(setpoints):
    setpoints.set("br", angle=0.2, speed=None, measured_angle=0.0)
    assert setpoints.get("br").speed == 0.0


@pytest.mark.parametrize("measured", [None, math.nan])
def test_a_speed_alone_is_refused_without_a_measured_angle(setpoints, measured):
    with pytest.raises(ValueError, match="no steering angle"):
        setpoints.set("bl", angle=None, speed=1.0, measured_angle=measured)


def test_any_setpoint_is_refused_without_a_measured_angle(setpoints):
    # the loops give a wheel with no steering angle no effort on either motor
    with pytest.raises(ValueError, match="no steering angle"):
        setpoints.set("bl", angle=0.2, speed=0.0, measured_angle=None)


@pytest.mark.parametrize(
    ("angle", "speed", "reason"),
    [(math.radians(91), 0.0, "90 deg"), (0.0, 4.5, "4.0 rad/s"), (None, None, "an angle or")],
)
def test_a_setpoint_beyond_the_limits_is_refused(setpoints, angle, speed, reason):
    with pytest.raises(ValueError, match=reason):
        setpoints.set("br", angle=angle, speed=speed, measured_angle=0.0)
    assert setpoints.message() == ([], [], [])


def test_a_cleared_wheel_is_left_out(setpoints):
    setpoints.set("br", angle=0.1, speed=0.0, measured_angle=0.0)
    setpoints.set("fr", angle=0.1, speed=0.0, measured_angle=0.0)
    setpoints.clear("br")
    assert setpoints.message()[0] == ["fr_steer", "fr_drive"]
    setpoints.clear_all()
    assert setpoints.message() == ([], [], [])
