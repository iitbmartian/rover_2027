"""ReadingHistory: the readings of one run, kept for the plot."""

import math

import pytest
from rover_bio_control.assay_supervisor.reading_history import ReadingHistory, TubeReading

pytestmark = pytest.mark.unit


def test_a_new_history_is_empty():
    history = ReadingHistory()
    assert history.is_empty
    assert history.tubes == ()
    assert history.series("t1_bradford") == ((), ())


def test_one_point_is_one_reading_per_tube():
    history = ReadingHistory()
    history.add(10.0, {"t1_bradford": 0.5, "t2_dpa": 1.5})
    assert not history.is_empty
    assert history.tubes == ("t1_bradford", "t2_dpa")
    assert history.series("t2_dpa") == ((10.0,), (1.5,))
    assert history.readings[0] == TubeReading(stamp_s=10.0, tube="t1_bradford", value=0.5)


def test_out_of_order_stamps_come_back_sorted():
    history = ReadingHistory()
    history.add(12.0, {"t1": 3.0})
    history.add(10.0, {"t1": 1.0})
    history.add(11.0, {"t1": 2.0})
    assert history.series("t1") == ((10.0, 11.0, 12.0), (1.0, 2.0, 3.0))


def test_all_nan_values_are_kept():
    history = ReadingHistory()
    history.add(1.0, {"t1": math.nan})
    stamps, values = history.series("t1")
    assert stamps == (1.0,) and math.isnan(values[0])
    assert history.all_nan


def test_clear_empties_it_for_a_new_run():
    history = ReadingHistory()
    history.add(1.0, {"t1": 1.0})
    history.clear()
    assert history.is_empty
    assert history.tubes == ()
