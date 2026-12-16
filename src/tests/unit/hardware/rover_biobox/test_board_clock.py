"""BoardClock stamps a frame from the board's uptime, as INTERFACE.md says."""

import pytest
from rover_biobox.biobox_driver.board_clock import BoardClock

WRAP_MS = 2**32  # a uint32 capture_ms, as the board file has it

pytestmark = pytest.mark.unit


def test_the_first_frame_is_stamped_with_its_arrival():
    assert BoardClock(WRAP_MS).stamp(5000, 0, 100.0) == pytest.approx(100.0)


def test_a_late_frame_keeps_the_offset():
    clock = BoardClock(WRAP_MS)
    clock.stamp(5000, 0, 100.0)
    # 200 ms of uptime later, but it arrived 300 ms later: the network delayed it
    assert clock.stamp(5200, 1, 100.3) == pytest.approx(100.2)


def test_an_early_frame_lowers_the_offset():
    clock = BoardClock(WRAP_MS)
    clock.stamp(5000, 0, 100.0)  # this one was delayed by 50 ms, unknown yet
    assert clock.stamp(5200, 1, 100.15) == pytest.approx(100.15)
    # the lowered offset stays for the frames after
    assert clock.stamp(5400, 2, 100.5) == pytest.approx(100.35)


def test_the_offset_is_never_raised():
    clock = BoardClock(WRAP_MS)
    clock.stamp(5000, 0, 100.0)
    clock.stamp(5200, 1, 100.9)
    assert clock.stamp(5400, 2, 100.4) == pytest.approx(100.4)


def test_a_smaller_sequence_is_a_reboot_that_resets_the_offset():
    clock = BoardClock(WRAP_MS)
    clock.stamp(5000, 10, 100.0)
    # after a reboot the uptime starts again: the old offset would stamp it far in the past
    assert clock.stamp(300, 0, 200.0) == pytest.approx(200.0)
    assert clock.stamp(500, 1, 200.25) == pytest.approx(200.2)


def test_the_uptime_wrap_continues_the_time():
    clock = BoardClock(WRAP_MS)
    top = 2**32 - 100
    clock.stamp(top, 7, 1000.0)
    # 200 ms later the uptime has wrapped to 100 ms, the sequence went on
    assert clock.stamp(100, 8, 1000.2) == pytest.approx(1000.2)
    assert clock.stamp(300, 9, 1000.4) == pytest.approx(1000.4)


def test_the_largest_values_are_stamped():
    clock = BoardClock(WRAP_MS)
    assert clock.stamp(2**32 - 1, 2**32 - 1, 50.0) == pytest.approx(50.0)


def test_a_reboot_with_a_larger_uptime_still_resets_the_offset():
    clock = BoardClock(WRAP_MS)
    clock.stamp(1000, 50, 100.0)
    clock.stamp(1200, 51, 100.2)
    # off for 10 s, rebooted, and its uptime at the first frame is past the old one
    assert clock.stamp(5000, 0, 110.0) == pytest.approx(110.0)


def test_a_16_bit_uptime_wraps_at_its_own_size():
    clock = BoardClock(2**16)
    first = clock.stamp(2**16 - 100, 0, 10.0)
    assert clock.stamp(50, 1, 10.2) - first == pytest.approx(0.15)
