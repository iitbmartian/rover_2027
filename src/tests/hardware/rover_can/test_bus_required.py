"""BUS_TESTS_REQUIRED=1 turns the skip of a bus test, when vcan0 is missing, into a failure."""

import can_boards
import pytest

pytestmark = pytest.mark.unit


@pytest.fixture
def no_bus(monkeypatch):
    monkeypatch.setattr(can_boards, "have_bus", lambda: False)


def test_a_missing_bus_skips_by_default(no_bus, monkeypatch):
    monkeypatch.delenv("BUS_TESTS_REQUIRED", raising=False)
    with pytest.raises(pytest.skip.Exception):
        can_boards.require_bus()


def test_a_missing_bus_fails_when_the_bus_is_required(no_bus, monkeypatch):
    monkeypatch.setenv("BUS_TESTS_REQUIRED", "1")
    with pytest.raises(pytest.fail.Exception, match="BUS_TESTS_REQUIRED"):
        can_boards.require_bus()
