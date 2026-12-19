"""SpeedAverage: 19/20 of the last speed and 1/20 of the new one, whatever the frame spacing."""

import math

import pytest
from rover_drive_control.estimation.speed_average import SpeedAverage, SpeedAverageSettings

pytestmark = pytest.mark.unit


def average(weight=0.05):
    return SpeedAverage(SpeedAverageSettings(new_weight=weight, weight_period=0.01))


def test_the_first_speed_is_taken_whole():
    assert average().update(2.0, 5.0) == 2.0


def test_a_new_speed_counts_one_twentieth():
    speed = average()
    speed.update(0.0, 0.00)
    assert speed.update(1.0, 0.01) == pytest.approx(0.05)
    assert speed.update(1.0, 0.02) == pytest.approx(0.0975)  # 0.95 * 0.05 + 0.05


def test_one_bad_reading_leaks_one_twentieth_and_fades():
    speed = average()
    speed.update(1.0, 0.00)
    assert speed.update(21.0, 0.01) == pytest.approx(2.0)
    assert speed.update(1.0, 0.02) == pytest.approx(1.95)


def test_a_late_frame_counts_as_much_as_the_frames_it_stands_for():
    steady, late = average(), average()
    for speed in (steady, late):
        speed.update(0.0, 0.00)
    steady.update(1.0, 0.01)
    assert late.update(1.0, 0.02) == pytest.approx(steady.update(1.0, 0.02))


def test_a_weight_of_one_is_no_averaging():
    speed = average(weight=1.0)
    speed.update(0.0, 0.00)
    assert speed.update(3.0, 0.01) == 3.0


def test_a_frame_of_the_same_or_an_earlier_time_changes_nothing():
    speed = average()
    speed.update(1.0, 0.01)
    assert speed.update(9.0, 0.01) == 1.0
    assert speed.update(9.0, 0.00) == 1.0


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_a_speed_that_is_no_number_is_left_out(bad):
    speed = average()
    assert speed.update(bad, 0.00) is None
    speed.update(1.0, 0.01)
    assert speed.update(bad, 0.02) == 1.0


def test_a_cleared_average_starts_at_the_next_speed():
    speed = average()
    speed.update(1.0, 0.00)
    speed.clear()
    assert speed.update(4.0, 0.01) == 4.0


def test_a_new_weight_keeps_the_speed():
    speed = average()
    speed.update(0.0, 0.00)
    speed.configure(SpeedAverageSettings(new_weight=0.5, weight_period=0.01))
    assert speed.update(1.0, 0.01) == pytest.approx(0.5)
