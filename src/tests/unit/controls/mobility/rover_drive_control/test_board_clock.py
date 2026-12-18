"""BoardClock: the 6 bit board time and the receive stamp give the time of each sample."""

import random

import pytest
from rover_drive_control.estimation.board_clock import BoardClock, BoardClockSettings

pytestmark = pytest.mark.unit


def clock(window=1.0):
    return BoardClock(BoardClockSettings(window=window))


def test_the_first_sample_is_at_its_receive_stamp():
    assert clock().sample_time(37, 64, 100.0) == pytest.approx(100.0)


def test_the_board_time_wrap_is_a_small_step():
    board = clock()
    first = board.sample_time(58, 64, 10.000)
    second = board.sample_time(4, 64, 10.010)  # example D of the issue
    assert second - first == pytest.approx(0.010)


def test_steps_follow_the_board_clock_not_the_jitter_of_the_receive_stamp():
    board = clock()
    rng = random.Random(3)
    times = []
    for k in range(300):
        stamp = 50.0 + k * 0.010 + rng.uniform(0.001, 0.006)  # bus and SPI delay
        times.append(board.sample_time((k * 10 + 13) % 64, 64, stamp))
    steps = [
        b - a for a, b in zip(times[50:], times[51:], strict=False)
    ]  # after the offset has settled
    assert max(abs(s - 0.010) for s in steps) < 0.0008  # only the offset estimate moves


def test_the_sample_time_carries_no_bus_delay_once_the_window_has_seen_a_fast_frame():
    board = clock(window=0.5)
    rng = random.Random(5)
    error = 0.0
    for k in range(200):
        true = 20.0 + k * 0.010
        delay = 0.0005 if k == 7 else rng.uniform(0.002, 0.006)
        sample = board.sample_time((k * 10) % 64, 64, true + delay)
        if 10 < k < 40:
            error = max(error, abs(sample - (true + 0.0005 - 0.0)))
    assert error < 0.0012


def test_lost_frames_up_to_a_few_wraps_are_resolved_by_the_receive_stamp():
    board = clock()
    board.sample_time(10, 64, 5.000)
    # 200 ms later, 20 frames lost: the board time alone cannot tell, the stamp can
    sample = board.sample_time((10 + 200) % 64, 64, 5.203)
    assert sample - 5.000 == pytest.approx(0.200, abs=0.004)


def test_a_gap_over_one_wrap_does_not_move_the_clock_backwards():
    board = clock()
    first = board.sample_time(0, 64, 1.0)
    assert board.sample_time(63, 64, 1.065) > first


def test_clear_starts_over_at_the_next_stamp():
    board = clock()
    board.sample_time(10, 64, 1.0)
    board.clear()
    assert board.sample_time(50, 64, 9.0) == pytest.approx(9.0)
