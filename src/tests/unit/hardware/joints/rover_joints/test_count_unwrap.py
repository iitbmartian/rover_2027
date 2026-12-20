"""CountUnwrap: a free running counter becomes one continuous count by the shortest step."""

import pytest
from rover_joints.common.count_unwrap import CountUnwrap, CountUnwrapSettings

pytestmark = pytest.mark.unit


def unwrap(counts_range=65536.0, max_gap=3.0):
    return CountUnwrap(CountUnwrapSettings(counts_range=counts_range, max_gap=max_gap))


def test_the_first_count_is_the_zero_of_the_continuous_count():
    assert unwrap().update(40000, 0.0) == 0.0


def test_a_step_forward_adds_up():
    counts = unwrap()
    counts.update(100, 0.0)
    assert counts.update(180, 0.01) == 80
    assert counts.update(185, 0.02) == 85


def test_the_wrap_at_the_range_is_a_small_step_both_ways():
    counts = unwrap()
    counts.update(65530, 0.0)
    assert counts.update(82, 0.01) == 88  # example C of the issue
    assert counts.update(65530, 0.02) == 0  # and back over the wrap


def test_the_step_is_the_shortest_one_either_side_of_half_the_range():
    forward = unwrap()
    forward.update(0, 0.0)
    assert forward.update(32767, 2.5) == 32767  # just under half: forward
    backward = unwrap()
    backward.update(0, 0.0)
    assert backward.update(32769, 2.5) == -32767  # just over half: backward


def test_a_step_no_motor_can_make_is_a_counter_that_restarted():
    counts = unwrap()
    counts.update(40000, 0.0)
    counts.update(40080, 0.01)
    assert counts.update(0, 0.02) == 80
    assert counts.restarted
    assert counts.update(90, 0.03) == 170


def test_a_restart_that_was_told_adds_no_step_however_small():
    counts = unwrap()
    counts.update(500, 0.0)
    counts.counter_restarted()
    assert counts.update(0, 0.01) == 0
    assert counts.restarted
    assert counts.update(40, 0.02) == 40


def test_a_lost_frame_loses_no_distance():
    counts = unwrap()
    counts.update(65300, 0.0)
    assert counts.update(120, 0.05) == 356  # four frames lost, over the wrap


def test_a_range_that_is_no_multiple_of_a_turn_causes_no_jump():
    # 65536 is no multiple of 16128: counts are never reduced modulo counts per turn
    counts = unwrap()
    counts.update(65000, 0.0)
    total = 0.0
    raw = 65000
    for i in range(1, 200):
        raw = (raw + 40) % 65536
        total = counts.update(raw, 0.01 * i)
    assert total == 40 * 199


def test_a_gap_beyond_max_gap_adds_no_step_and_says_so():
    counts = unwrap(max_gap=3.0)
    counts.update(100, 0.0)
    counts.update(200, 0.01)
    assert not counts.restarted
    assert counts.update(30000, 3.5) == 100  # the step over 3.5 s cannot be told
    assert counts.restarted
    assert counts.update(30010, 3.51) == 110
    assert not counts.restarted


def test_a_clock_that_goes_back_restarts_like_a_gap():
    counts = unwrap()
    counts.update(100, 5.0)
    counts.update(150, 5.01)
    counts.update(900, 1.0)
    assert counts.restarted


def test_clear_forgets_the_count():
    counts = unwrap()
    counts.update(10, 0.0)
    counts.update(20, 0.01)
    counts.clear()
    assert counts.update(500, 0.02) == 0.0
