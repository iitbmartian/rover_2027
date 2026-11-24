import pytest
from rover_test_utils import wait_for

pytestmark = pytest.mark.unit


def test_returns_the_truthy_value():
    assert wait_for(lambda: "done", timeout=1.0) == "done"


def test_waits_until_the_condition_becomes_true():
    calls = []

    def ready():
        calls.append(1)
        return len(calls) >= 3

    assert wait_for(ready, timeout=2.0)
    assert len(calls) == 3


def test_failure_says_what_was_awaited():
    with pytest.raises(AssertionError, match="a message on /x"):
        wait_for(lambda: False, timeout=0.1, what="a message on /x")
