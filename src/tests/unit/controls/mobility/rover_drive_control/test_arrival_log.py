"""How old and how fast a stream is, counted from the times its messages arrived."""

import math

import pytest
from rover_drive_control.health.rules.arrival_log import ArrivalLog

pytestmark = pytest.mark.unit


def feed(log, key, start, stop, rate):
    """Arrivals of `key` from start up to stop (s), `rate` times per second."""
    step = 1.0 / rate
    for i in range(round((stop - start) * rate) + 1):
        log.note(key, start + i * step)


def test_a_key_that_never_arrived_is_unseen_and_infinitely_old():
    log = ArrivalLog(window=2.0)
    assert not log.seen("fl_drive")
    assert log.age("fl_drive", 5.0) == math.inf
    assert log.rate("fl_drive", 5.0) == 0.0


def test_the_age_counts_from_the_last_arrival():
    log = ArrivalLog(window=2.0)
    log.note("fl_drive", 1.0)
    log.note("fl_drive", 1.5)
    assert log.seen("fl_drive")
    assert log.age("fl_drive", 1.75) == pytest.approx(0.25)


def test_the_rate_is_the_arrivals_per_second_of_the_window():
    log = ArrivalLog(window=2.0)
    feed(log, "fl_drive", 0.0, 3.0, rate=50.0)
    assert log.rate("fl_drive", 3.0) == pytest.approx(50.0)


def test_one_arrival_is_no_rate_yet():
    log = ArrivalLog(window=2.0)
    log.note("fl_drive", 1.0)
    assert log.rate("fl_drive", 1.0) == 0.0


def test_the_rate_falls_to_zero_once_the_arrivals_leave_the_window():
    log = ArrivalLog(window=2.0)
    feed(log, "fl_drive", 0.0, 1.0, rate=50.0)
    assert log.rate("fl_drive", 1.0) == pytest.approx(50.0)
    assert log.rate("fl_drive", 4.0) == 0.0
    assert log.age("fl_drive", 4.0) == pytest.approx(3.0)


def test_each_key_has_its_own_clock():
    log = ArrivalLog(window=2.0)
    log.note("fl_drive", 1.0)
    log.note("fr_drive", 2.0)
    assert log.age("fl_drive", 2.5) == pytest.approx(1.5)
    assert log.age("fr_drive", 2.5) == pytest.approx(0.5)


def test_a_clock_that_jumped_back_starts_the_key_again():
    log = ArrivalLog(window=2.0)
    feed(log, "fl_drive", 100.0, 101.0, rate=10.0)
    log.note("fl_drive", 5.0)
    assert log.age("fl_drive", 5.5) == pytest.approx(0.5)
    assert log.rate("fl_drive", 5.5) == 0.0


def test_an_arrival_from_the_future_is_not_a_fresh_age():
    log = ArrivalLog(window=2.0)
    log.note("fl_drive", 10.0)
    assert log.age("fl_drive", 9.0) == math.inf
