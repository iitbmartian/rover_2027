"""Command encoding and raw values of the wheel boards, hand checked."""

import math

import pytest
from rover_actuators.protocol import duty_to_dir_pwm
from rover_drive_adapter.command.duty_shaper import DutyShaper

pytestmark = pytest.mark.unit


def test_shape_duty_zero_stays_zero():
    assert DutyShaper.shape(0.0, deadband=0.1) == 0.0


def test_shape_duty_deadband_lift_sign_and_cap():
    assert DutyShaper.shape(0.01, deadband=0.1) == pytest.approx(0.1 + 0.9 * 0.01)
    assert DutyShaper.shape(-1.0, deadband=0.1) == pytest.approx(-1.0)
    assert DutyShaper.shape(1.0, max_duty=0.8) == pytest.approx(0.8)


@pytest.mark.parametrize("u", [1.5, -3.0])
def test_an_effort_beyond_one_stays_within_the_largest_duty(u):
    assert DutyShaper.shape(u, deadband=0.1, max_duty=0.6) == pytest.approx(math.copysign(0.6, u))
    assert DutyShaper.shape(u, max_duty=0.6) == pytest.approx(math.copysign(0.6, u))


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_an_effort_that_is_not_finite_gives_no_duty(bad):
    assert DutyShaper.shape(bad, deadband=0.1) == 0.0


def test_duty_to_dir_pwm_matches_the_electronics_convention():
    # count = round(duty * 255) clamped, sent as [count > 0, |count|]
    assert duty_to_dir_pwm(1.0) == (True, 255)
    assert duty_to_dir_pwm(-0.5) == (False, 128)
    assert duty_to_dir_pwm(0.0) == (False, 0)
    assert duty_to_dir_pwm(2.0, pwm_max=127) == (True, 127)
