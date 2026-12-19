"""The rate of a value over a window of samples."""

import pytest
from rover_drive_control.estimation.rate_window import RateWindow

pytestmark = pytest.mark.unit


def test_the_rate_is_none_until_there_are_two_samples():
    rate = RateWindow(0.04)
    assert rate.add(0.0, 0.0) is None
    assert rate.add(0.02, 0.01) == pytest.approx(0.5)


def test_the_window_slides_and_keeps_one_sample_a_window_old():
    rate = RateWindow(0.04)
    values = [rate.add(i * 0.02, i * i * 0.01) for i in range(6)]
    # the last rate runs over 0.04 s: (0.25 - 0.09) / 0.04
    assert values[-1] == pytest.approx(4.0)


def test_a_clock_that_jumps_back_starts_over():
    rate = RateWindow(0.04)
    rate.add(1.0, 0.0)
    rate.add(1.02, 1.0)
    assert rate.add(0.5, 3.0) is None
    assert rate.add(0.52, 3.1) == pytest.approx(5.0)


def test_a_repeated_time_clears_the_window():
    rate = RateWindow(0.04)
    rate.add(0.0, 0.0)
    assert rate.add(0.0, 1.0) is None


def test_clear_forgets_the_samples():
    rate = RateWindow(0.04)
    rate.add(0.0, 0.0)
    rate.clear()
    assert rate.add(0.02, 1.0) is None
