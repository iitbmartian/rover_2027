"""The arming and reset rules."""

import pytest
from rover_drive_control.loops.arming import ArmingRule

pytestmark = pytest.mark.unit

JOINTS = ("a", "b")
RULE = ArmingRule(max_speed=0.05, reset_time=0.1)


def test_only_joints_above_the_limit_move_fastest_first():
    assert RULE.moving({"a": 0.1, "b": -2.0}, JOINTS) == ["b", "a"]
    assert RULE.moving({"a": 0.05, "b": 0.0}, JOINTS) == []
    assert RULE.moving({}, JOINTS) == []


def test_the_enable_is_dropped_only_when_a_brake_ends():
    assert RULE.reset_until("braking", "running", 10.0) == pytest.approx(10.1)
    for old, new in [("running", "braking"), ("disarmed", "running"), ("braking", "estop")]:
        assert RULE.reset_until(old, new, 10.0) is None
