"""The brake latch: stop at once, release only on a deliberate request."""

import pytest
from rover_safety.brake.brake_latch import BrakeLatch

pytestmark = pytest.mark.unit

HOLDOFF = 0.7


def latch(stopped=False):
    """A latch, engaged by a request at time 0 when stopped."""
    made = BrakeLatch(HOLDOFF)
    if stopped:
        made.request(True, 0.0)
    return made


def test_it_starts_released():
    assert not latch().engaged


def test_a_stop_request_engages_at_once_and_repeats_harmlessly():
    e = latch()
    assert e.request(True, 0.0)
    assert e.request(True, 5.0)


def test_a_release_request_releases_after_the_holdoff():
    e = latch()
    e.request(True, 0.0)
    assert e.request(False, HOLDOFF + 0.01) is False


def test_a_release_right_after_a_press_is_ignored():
    e = latch()
    e.request(True, 0.0)
    assert e.request(False, 0.3) is True


def test_every_request_restarts_the_holdoff():
    e = latch()
    for t in (0.0, 0.5, 1.0, 1.5, 2.0):  # a held key
        e.request(t == 0.0, t)
        assert e.engaged
    assert e.request(False, 2.0 + HOLDOFF + 0.01) is False


def test_a_release_when_not_engaged_stays_released():
    e = latch()
    assert e.request(False, 1.0) is False


def test_a_stop_is_released_only_by_a_request():
    e = latch(stopped=True)
    assert e.request(False, HOLDOFF + 0.01) is False


def test_a_stop_is_answered_ok():
    answer = latch().ask(True, 0.0)
    assert answer.success and answer.message == "stopped"


def test_a_release_after_the_holdoff_is_answered_ok():
    e = latch()
    e.ask(True, 0.0)
    answer = e.ask(False, HOLDOFF + 0.01)
    assert answer.success and answer.message == "released"
    assert not e.engaged


def test_an_early_release_is_refused_with_the_reason():
    e = latch()
    e.ask(True, 0.0)
    answer = e.ask(False, 0.3)
    assert not answer.success
    assert answer.message == "refused: released less than holdoff after the last request"
    assert e.engaged


def test_a_refused_release_still_restarts_the_holdoff():
    e = latch()
    e.ask(True, 0.0)
    e.ask(False, 0.5)
    assert not e.ask(False, 1.0).success  # 0.5 s after the refused one
    assert e.ask(False, 1.0 + HOLDOFF + 0.01).success


def test_a_release_when_already_released_is_answered_ok_even_when_early():
    e = latch()
    e.ask(False, 0.0)
    assert e.ask(False, 0.1).success


def test_the_answer_leaves_the_state_as_request_does():
    a, b = latch(stopped=True), latch(stopped=True)
    for stop, now in [(False, 0.0), (True, 0.2), (False, 0.4), (False, 2.0)]:
        a.ask(stop, now)
        b.request(stop, now)
        assert a.engaged == b.engaged
