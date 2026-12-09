"""OpenCall: a request that gets no answer is dropped after its limit, and a late answer ignored."""

import pytest
from rover_can_supervisor.open_call import OpenCall

pytestmark = pytest.mark.unit


def test_a_call_stays_open_until_its_limit_then_is_dropped_once():
    dropped = []
    call = OpenCall(2.0)
    call.start("ask", 10.0, dropped.append)
    assert call.is_open
    assert not call.expire(12.0)  # exactly the limit: still waiting
    assert call.expire(12.1)
    assert dropped == ["ask"]
    assert not call.is_open
    assert not call.expire(99.0)
    assert dropped == ["ask"]


def test_an_answer_closes_the_call_and_nothing_is_dropped_later():
    dropped = []
    call = OpenCall(2.0)
    call.start("ask", 0.0, dropped.append)
    assert call.finish("ask")
    assert not call.is_open
    assert not call.expire(50.0)
    assert dropped == []


def test_the_late_answer_of_a_dropped_call_is_ignored():
    call = OpenCall(1.0)
    call.start("old", 0.0, lambda late: None)
    call.expire(5.0)
    call.start("new", 5.0, lambda late: None)
    assert not call.finish("old")
    assert call.is_open  # the new call is still waiting for its own answer
    assert call.finish("new")


def test_a_call_that_never_started_is_not_open():
    call = OpenCall(1.0)
    assert not call.is_open
    assert not call.expire(10.0)
    assert not call.finish("anything")
