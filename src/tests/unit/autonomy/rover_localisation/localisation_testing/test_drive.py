"""The scripted drive of the quick comparison: its path and its truth."""

import math

import pytest
from localisation_testing.drive import SEGMENTS, advance, steer_at

pytestmark = pytest.mark.unit


def test_the_path_goes_through_its_segments_and_ends():
    assert steer_at(0.0) == 0.0
    assert steer_at(20.0) == pytest.approx(math.radians(25.0))
    assert steer_at(50.0) == pytest.approx(-math.radians(25.0))
    assert steer_at(sum(duration for duration, _ in SEGMENTS)) is None


def test_the_truth_moves_along_the_steer_angle():
    assert advance((1.0, 2.0), 0.0, 2.0) == pytest.approx((2.0, 2.0))
    assert advance((0.0, 0.0), math.pi / 2, 2.0) == pytest.approx((0.0, 1.0))
