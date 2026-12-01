"""Command encoding and raw values of the electronics interface, hand checked."""

import math
from types import SimpleNamespace

import pytest
from rover_drive_io.motor import shape_duty
from rover_mobility_can.protocol import (
    counts_to_rad,
    duty_to_dir_pwm,
    field,
    frame_has_data,
)

pytestmark = pytest.mark.unit


def test_shape_duty_zero_stays_zero():
    assert shape_duty(0.0, deadband=0.1) == 0.0


def test_shape_duty_deadband_lift_sign_and_cap():
    assert shape_duty(0.01, deadband=0.1) == pytest.approx(0.1 + 0.9 * 0.01)
    assert shape_duty(-1.0, deadband=0.1) == pytest.approx(-1.0)
    assert shape_duty(1.0, max_duty=0.8) == pytest.approx(0.8)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_an_effort_that_is_not_finite_gives_no_duty(bad):
    assert shape_duty(bad, deadband=0.1) == 0.0


def test_duty_to_dir_pwm_matches_the_electronics_convention():
    # count = round(duty * 255) clamped, sent as [count > 0, |count|]
    assert duty_to_dir_pwm(1.0) == (True, 255)
    assert duty_to_dir_pwm(-0.5) == (False, 128)
    assert duty_to_dir_pwm(0.0) == (False, 0)
    assert duty_to_dir_pwm(2.0, pwm_max=127) == (True, 127)


def test_counts_to_rad_wraps_and_offsets():
    assert counts_to_rad(64, 256) == pytest.approx(math.pi / 2)
    assert counts_to_rad(192, 256) == pytest.approx(-math.pi / 2)
    assert counts_to_rad(10, 256, offset_counts=10) == pytest.approx(0.0)


def test_field_reads_suffixed_and_plain_names():
    msg = SimpleNamespace(explicit_mag_fl=5, drive_quad=7)
    assert field(msg, "explicit_mag", "fl") == 5
    assert field(msg, "drive_quad", "fl") == 7
    assert field(msg, "explicit_imu", "fl") is None


def test_all_zero_data_does_not_count():
    assert not frame_has_data(0, 0, 0, 0)
    assert not frame_has_data(None, None, None, 0)
    assert not frame_has_data()
    assert frame_has_data(0, 0, 0, -1)
    assert frame_has_data(17, 0, 0, 0)
