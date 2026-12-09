"""When the loops that run elsewhere are reset."""

import pytest
from rover_drive_control.loops.remote_reset import RemoteResetRule

pytestmark = pytest.mark.unit

RULE = RemoteResetRule(reset_time=0.1)


def test_the_enable_is_dropped_only_when_a_brake_ends():
    assert RULE.until("braking", "running", 10.0) == pytest.approx(10.1)
    for old, new in [
        ("running", "braking"),
        ("feedback_stale", "running"),
        ("braking_stale", "running"),
        ("braking", "estop"),
        ("init", "running"),
    ]:
        assert RULE.until(old, new, 10.0) is None


def test_the_drop_lasts_as_long_as_the_reset_time():
    assert RemoteResetRule(reset_time=0.5).until("braking", "running", 2.0) == pytest.approx(2.5)
