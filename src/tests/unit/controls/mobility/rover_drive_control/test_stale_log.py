"""What the controller says in its log when a wheel loses its feedback or gets it back."""

import pytest
from rover_drive_control.loops.stale_feedback import StaleFeedback
from rover_drive_control.loops.stale_log import StaleLog

pytestmark = pytest.mark.unit

INF = float("inf")


def lost(*wheels, age=0.4):
    return StaleFeedback({f"{wheel}_drive": age for wheel in wheels})


def test_a_wheel_that_had_feedback_and_lost_it_is_reported_once():
    log = StaleLog(period=5.0)
    said = log.lines(lost("fl"), 1.0)
    assert said == [("warn", "wheel fl: feedback lost, its loops give zero effort")]
    assert log.lines(lost("fl", age=0.6), 1.1) == []


def test_a_wheel_that_never_reported_is_not_reported_lost_nor_back():
    log = StaleLog(period=5.0)
    assert log.lines(lost("fl", "fr", age=INF), 0.0) == []
    assert log.lines(lost("fr", age=INF), 0.5) == []  # fl reports for the first time


def test_a_wheel_that_was_reported_lost_is_reported_back():
    log = StaleLog(period=5.0)
    log.lines(lost("fl"), 1.0)
    assert log.lines(StaleFeedback(), 2.0) == [
        ("info", "wheel fl: feedback is back, its loops run again")
    ]


def test_a_wheel_that_flaps_is_reported_lost_at_most_once_per_period():
    log = StaleLog(period=5.0)
    said = []
    for step in range(10):  # lost, back, lost, back ... every 0.2 s
        said += log.lines(lost("fl") if step % 2 == 0 else StaleFeedback(), step * 0.2)
    assert [level for level, _ in said] == ["warn", "info"]  # the first loss and its return
    said = log.lines(lost("fl"), 6.0)  # a period later it speaks again
    assert [level for level, _ in said] == ["warn"]


def test_each_wheel_has_its_own_period():
    log = StaleLog(period=5.0)
    log.lines(lost("fl"), 1.0)
    assert [t for _, t in log.lines(lost("fl", "br"), 1.1)] == [
        "wheel br: feedback lost, its loops give zero effort"
    ]
