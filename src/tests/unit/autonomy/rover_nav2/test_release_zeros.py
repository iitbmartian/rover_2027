"""The window of zeros after an e-stop release."""

import pytest
from rover_nav2.release_zeros import ReleaseZeros

pytestmark = pytest.mark.unit


def due_at(zeros, times):
    return [zeros.due(t) for t in times]


def test_nothing_is_due_before_a_release():
    assert due_at(ReleaseZeros(0.3, 1.0), [0.0, 5.0]) == [False, False]


def test_zeros_start_after_the_delay_and_last_the_duration():
    zeros = ReleaseZeros(0.3, 1.0)
    zeros.schedule(10.0)
    assert due_at(zeros, [10.0, 10.2]) == [False, False]
    assert due_at(zeros, [10.5, 10.8, 11.25]) == [True, True, True]
    assert zeros.due(11.4) is False
    assert zeros.due(11.5) is False, "the window stays closed"


def test_a_second_release_message_does_not_move_the_window():
    zeros = ReleaseZeros(0.3, 1.0)
    zeros.schedule(10.0)
    zeros.schedule(10.9)
    assert zeros.due(11.25) is True
    assert zeros.due(11.4) is False


def test_a_new_stop_ends_the_zeros_and_a_later_release_opens_them_again():
    zeros = ReleaseZeros(0.3, 1.0)
    zeros.schedule(10.0)
    assert zeros.due(10.5) is True
    zeros.cancel()
    assert zeros.due(10.6) is False
    zeros.schedule(20.0)
    assert due_at(zeros, [20.2, 20.4]) == [False, True]
