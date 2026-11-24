"""Ramps and angle wrapping. Expected values are worked out by hand."""

import math

import pytest
from rover_gazebo.limits import angle_ramp, ramp

pytestmark = pytest.mark.unit


def test_ramp_moves_toward_target_by_at_most_max_delta():
    assert ramp(0.0, 1.0, 0.1) == pytest.approx(0.1)
    assert ramp(0.0, -1.0, 0.1) == pytest.approx(-0.1)


def test_ramp_does_not_overshoot():
    assert ramp(0.95, 1.0, 0.1) == 1.0
    assert ramp(-0.95, -1.0, 0.1) == -1.0


def test_ramp_holds_at_target_and_with_zero_step():
    assert ramp(0.5, 0.5, 0.1) == 0.5
    assert ramp(0.3, 1.0, 0.0) == 0.3


def test_ramp_is_the_same_going_up_and_down():
    assert ramp(1.0, 0.0, 0.25) == pytest.approx(0.75)


def test_angle_ramp_takes_the_short_way_across_the_wrap():
    # 3.1 to -3.1 is 0.083 rad the short way round, not 6.2
    assert angle_ramp(3.1, -3.1, 0.5) == pytest.approx(-3.1)
    # from -3.1 toward 3.1 one small step goes negative, through the wrap
    assert angle_ramp(-3.1, 3.1, 0.01) == pytest.approx(-3.11)


def test_angle_ramp_plain_step():
    assert angle_ramp(0.0, 3.14159, 0.5) == pytest.approx(0.5)
    assert angle_ramp(0.0, -1.5708, 0.02) == pytest.approx(-0.02)


def test_angle_ramp_result_is_wrapped_into_minus_pi_to_pi():
    # 3.1 plus 0.1 is 3.2, which is 3.2 - 2*pi = -3.0831853 once wrapped
    assert angle_ramp(3.1, 3.2, 1.0) == pytest.approx(3.2 - 2 * math.pi)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_target_does_not_move_the_value(bad):
    assert ramp(0.4, bad, 0.1) == 0.4
    assert angle_ramp(0.4, bad, 0.1) == 0.4
