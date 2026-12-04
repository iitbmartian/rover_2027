"""The scripted drive of the filter comparison: its path, its truth and its error figures."""

import math

import pytest
from localisation_testing.compare import table
from localisation_testing.drive import SEGMENTS, advance, errors, steer_at

pytestmark = pytest.mark.unit


def test_the_path_goes_through_its_segments_and_ends():
    assert steer_at(0.0) == 0.0
    assert steer_at(20.0) == pytest.approx(math.radians(25.0))
    assert steer_at(50.0) == pytest.approx(-math.radians(25.0))
    assert steer_at(sum(duration for duration, _ in SEGMENTS)) is None


def test_the_truth_moves_along_the_steer_angle():
    assert advance((1.0, 2.0), 0.0, 2.0) == pytest.approx((2.0, 2.0))
    assert advance((0.0, 0.0), math.pi / 2, 2.0) == pytest.approx((0.0, 1.0))


def test_the_error_is_measured_from_the_first_position_against_the_truth_at_each_time():
    track = [(0.0, 0.0, 0.0), (10.0, 10.0, 0.0)]
    exact = [(t, 5.0 + t, -1.0) for t in range(11)]  # offset start, then exactly right
    assert errors(exact, track)["max"] == pytest.approx(0.0)
    off = [(t, t, 0.1 * t) for t in range(11)]
    result = errors(off, track)
    assert result["final"] == pytest.approx(1.0) and result["max"] == pytest.approx(1.0)
    assert result["rms"] == pytest.approx(math.sqrt(sum((0.1 * t) ** 2 for t in range(11)) / 11))


def test_too_few_messages_give_no_figures_and_the_table_says_so():
    assert errors([(0.0, 0.0, 0.0)], [(0.0, 0.0, 0.0), (1.0, 1.0, 0.0)]) is None
    assert "no estimate" in table({"ekf": None})
