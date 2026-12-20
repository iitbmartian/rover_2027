"""Sampler: the newest feed frame once per sample_period, never a frame twice, no queue."""

import pytest
from rover_bio_control.assay_supervisor.sampler import Sampler

pytestmark = pytest.mark.unit

PERIOD = 1.0


def running(now=99.0):
    """A sampler started a period before 100.0, so its first sample is due at 100.0."""
    sampler = Sampler(PERIOD)
    sampler.start(now)
    return sampler


def test_one_frame_per_period():
    sampler = running()
    sampler.on_frame(b"a", 5.0)
    frame = sampler.due(100.0)
    assert (frame.jpeg, frame.stamp_s) == (b"a", 5.0)
    sampler.on_frame(b"b", 5.2)
    assert sampler.due(100.5) is None  # not due yet, and not counted stale
    frame = sampler.due(101.0)
    assert frame.jpeg == b"b"
    assert (sampler.sample_count, sampler.stale_count) == (2, 0)


def test_the_newest_frame_is_taken():
    sampler = running()
    sampler.on_frame(b"a", 5.0)
    sampler.on_frame(b"b", 5.2)
    assert sampler.due(100.0).jpeg == b"b"


def test_no_new_frame_is_stale():
    sampler = running()
    assert sampler.due(100.0) is None  # no frame at all
    sampler.on_frame(b"a", 5.0)
    assert sampler.due(101.0).jpeg == b"a"
    assert sampler.due(102.0) is None  # the same frame again
    sampler.on_frame(b"old", 4.0)
    assert sampler.due(103.0) is None  # older than the last sampled one
    assert (sampler.sample_count, sampler.stale_count) == (1, 3)


def test_a_pending_estimate_skips_the_sample():
    sampler = running()
    sampler.on_frame(b"a", 5.0)
    sampler.due(100.0)
    sampler.mark_pending()
    sampler.on_frame(b"b", 6.0)
    assert sampler.due(101.0) is None
    assert sampler.stale_count == 1
    sampler.mark_done()
    assert sampler.due(102.0).jpeg == b"b"


def test_a_late_tick_does_not_sample_twice_to_catch_up():
    sampler = running()
    sampler.on_frame(b"a", 5.0)
    sampler.due(100.0)
    sampler.on_frame(b"b", 6.0)
    assert sampler.due(103.5).jpeg == b"b"
    sampler.on_frame(b"c", 7.0)
    assert sampler.due(103.6) is None
    assert sampler.due(104.0).jpeg == b"c"


def test_nothing_is_due_when_stopped_and_stop_when_idle_is_harmless():
    sampler = Sampler(PERIOD)
    sampler.stop()
    sampler.on_frame(b"a", 5.0)
    assert sampler.due(100.0) is None
    assert not sampler.is_running
    s = running()
    s.stop()
    assert not s.is_running and s.due(200.0) is None


def test_a_double_start_keeps_the_run_going():
    sampler = running()
    sampler.on_frame(b"a", 5.0)
    sampler.due(100.0)
    sampler.start(100.2)
    assert sampler.sample_count == 1
    assert sampler.due(100.5) is None


def test_a_new_start_after_stop_counts_from_zero_and_forgets_the_last_frame():
    sampler = running()
    sampler.on_frame(b"a", 5.0)
    sampler.due(100.0)
    sampler.mark_pending()
    sampler.stop()
    sampler.start(200.0)
    assert (sampler.sample_count, sampler.stale_count) == (0, 0)
    assert sampler.due(200.0) is None  # not due yet
    assert sampler.due(201.0) is None  # frame a belongs to the run before
    sampler.on_frame(b"b", 9.0)
    assert sampler.due(202.0).jpeg == b"b"


def test_a_sample_due_while_the_feed_is_unusable_is_stale():
    sampler = running()
    sampler.on_frame(b"a", 5.0)
    assert sampler.due(100.0, usable=False) is None
    assert (sampler.sample_count, sampler.stale_count) == (0, 1)
    assert sampler.due(100.5, usable=False) is None  # not due: not counted
    assert sampler.stale_count == 1
    sampler.on_frame(b"b", 6.0)
    assert sampler.due(101.0).jpeg == b"b"
