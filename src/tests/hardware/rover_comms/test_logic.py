"""Silence counting and the restart decision."""

import pytest
from rover_comms.logic import Silence, Supervisor

pytestmark = pytest.mark.unit


def test_silence_counts_from_the_start_until_a_beat():
    s = Silence(10.0)
    assert s.age(10.4) == pytest.approx(0.4)
    s.heard(12.0)
    assert s.age(12.1) == pytest.approx(0.1)


def test_no_restart_while_the_heartbeat_is_recent():
    assert not Supervisor(10, 60, 0).should_restart(5, True, 100)


def test_restart_when_silent_long_and_the_peer_answers():
    assert Supervisor(10, 60, 0).should_restart(11, True, 100)


def test_no_restart_when_the_radio_is_down_too():
    assert not Supervisor(10, 60, 0).should_restart(30, False, 100)


def test_no_second_restart_within_the_cooldown():
    s = Supervisor(10, 60, 0)
    assert s.should_restart(11, True, 100)
    s.restarted(100)
    assert not s.should_restart(30, True, 130)
    assert s.should_restart(70, True, 161)
