"""ContinuousAngle: the steering angle goes on through 180 deg instead of jumping by a turn."""

import math

import pytest
from rover_joints.wheels.steering.continuous_angle import ContinuousAngle
from rover_joints.wheels.steering.steer_filter import SteerFilter, SteerFilterSettings

pytestmark = pytest.mark.unit


def test_an_angle_that_wraps_goes_on_in_the_same_direction():
    angle = ContinuousAngle()
    seen = [angle.update(math.radians(a)) for a in (150.0, 170.0, -170.0, -165.0)]
    assert [round(math.degrees(a)) for a in seen] == [150, 170, 190, 195]


def test_it_goes_the_other_way_round_as_well_and_comes_back_to_the_range():
    angle = ContinuousAngle()
    for a in (-150.0, -170.0, 170.0, 165.0):
        last = angle.update(math.radians(a))
    assert math.degrees(last) == pytest.approx(-195.0)
    for a in (-170.0, -150.0, -100.0, -10.0):
        last = angle.update(math.radians(a))
    assert math.degrees(last) == pytest.approx(-10.0)


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_a_wrong_turn_is_taken_back_as_no_wheel_can_stand_there(side):
    """bl on the rover, 2026-12-21: at its end stop at -137 deg, it was reported at 223 deg and the
    loop pushed it into the stop."""
    angle = ContinuousAngle()
    angle.update(math.radians(side * 60.0))  # a wrong reading, or most of a turn in a dropout
    found = angle.update(math.radians(side * -137.0))
    assert math.degrees(found) == pytest.approx(side * -137.0)


def test_the_first_angle_after_a_restart_stays_in_the_range():
    angle = ContinuousAngle()
    angle.update(math.radians(179.0))
    angle.update(math.radians(-179.0))
    angle.restart()
    assert angle.update(math.radians(-179.0)) == pytest.approx(math.radians(-179.0))


def test_a_wheel_turned_from_0_to_130_deg_with_the_zero_60_deg_off_has_no_jump():
    """The fault of the rover: the filter reports 60 ... 150 and then -170."""
    steer, angle, seen = SteerFilter(SteerFilterSettings()), ContinuousAngle(), []
    for k in range(1301):
        true = k * 0.1  # deg, 13 s
        magnet = round((true + 60.0) / 360.0 * 4096) % 4096
        estimate = steer.update(k * 0.01, magnet=magnet, encoder=true / 360 * 16128, rate=0.1745)
        seen.append(math.degrees(angle.update(estimate.angle)))
    assert min(seen) > 55.0 and seen[-1] == pytest.approx(190.0, abs=3.0)
    assert max(abs(b - a) for a, b in zip(seen, seen[1:], strict=False)) < 2.0
