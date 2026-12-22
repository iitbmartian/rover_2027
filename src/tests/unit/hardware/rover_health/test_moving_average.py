"""The moving average of the last few readings, which smooths the power box values."""

import math

import pytest
from rover_health.power_box.moving_average import MovingAverage

pytestmark = pytest.mark.unit


def test_it_gives_the_mean_of_the_last_count_readings_and_drops_the_oldest():
    average = MovingAverage(3)
    assert [average.take(value) for value in (3.0, 6.0, 9.0, 12.0)] == [3.0, 4.5, 6.0, 9.0]


def test_a_count_of_one_passes_each_reading_through():
    average = MovingAverage(1)
    assert [average.take(value) for value in (1.0, 5.0, 2.0)] == [1.0, 5.0, 2.0]


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_a_reading_that_is_not_finite_is_left_out(bad):
    average = MovingAverage(3)
    average.take(2.0)
    assert average.take(bad) == 2.0


def test_it_is_nan_until_a_finite_reading_came():
    assert math.isnan(MovingAverage(3).take(math.nan))


@pytest.mark.parametrize("count", [0, -1, 2.5, True])
def test_a_count_that_is_not_a_whole_number_above_zero_is_refused(count):
    with pytest.raises(ValueError, match="count"):
        MovingAverage(count)
