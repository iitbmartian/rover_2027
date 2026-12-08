"""The arming and reset rules."""

import pytest
from rover_drive_control.arming import moving_joints, reset_window

pytestmark = pytest.mark.unit

JOINTS = ("a", "b")


def test_only_joints_above_the_limit_move_fastest_first():
    assert moving_joints({"a": 0.1, "b": -2.0}, JOINTS, 0.05) == ["b", "a"]
    assert moving_joints({"a": 0.05, "b": 0.0}, JOINTS, 0.05) == []
    assert moving_joints({}, JOINTS, 0.05) == []


def test_the_enable_is_dropped_only_when_a_brake_ends():
    assert reset_window("braking", "running", 10.0, 0.1) == pytest.approx(10.1)
    for old, new in [("running", "braking"), ("disarmed", "running"), ("braking", "estop")]:
        assert reset_window(old, new, 10.0, 0.1) is None
