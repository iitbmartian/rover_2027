"""The drive runs only while every wheel board is healthy in a fresh report."""

import pytest
from rover_actuators.stm32_blackpill.board_stop import BoardStop
from rover_msgs.msg import BoardHealth

pytestmark = pytest.mark.unit


def boards(**states):
    wanted = dict.fromkeys(("fl", "fr", "bl", "br"), BoardHealth.HEALTHY) | states
    return [BoardHealth(name=n, state=s) for n, s in wanted.items()]


def test_blocked_until_a_fresh_report_has_every_board_healthy():
    stop = BoardStop(required=True, timeout=2.0)
    assert stop.blocked(0.0)
    stop.take(boards(), 1.0)
    assert stop.blocked(2.9) == ""
    assert "fresh" in stop.blocked(3.1)
    stop.take(boards(br=BoardHealth.LOST), 4.0)
    assert "br" in stop.blocked(4.0)


def test_not_required_never_blocks():
    assert BoardStop(required=False, timeout=2.0).blocked(0.0) == ""
