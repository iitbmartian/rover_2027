"""ArmKeys: which pair of keys moves which arm joint, and what may not be a key."""

import pytest
from rover_teleop.arm.arm_keys import ArmKeys

pytestmark = pytest.mark.unit

TABLE = {"shoulder": ("r", "f"), "elbow": ("t", "g")}


def test_the_first_key_of_a_pair_is_plus_and_the_second_minus():
    keys = ArmKeys(TABLE)
    assert keys.deflections({"r"}) == {"shoulder": 1.0, "elbow": 0.0}
    assert keys.deflections({"f", "t"}) == {"shoulder": -1.0, "elbow": 1.0}


def test_both_keys_of_a_pair_cancel_and_other_keys_do_nothing():
    keys = ArmKeys(TABLE)
    assert keys.deflections({"r", "f", "w"}) == {"shoulder": 0.0, "elbow": 0.0}


def test_keys_lists_every_key_of_the_table():
    assert sorted(ArmKeys(TABLE).keys) == ["f", "g", "r", "t"]


def test_a_key_used_twice_is_refused_by_name():
    with pytest.raises(ValueError, match="'r'.*shoulder.*elbow"):
        ArmKeys({"shoulder": ("r", "f"), "elbow": ("r", "g")})


def test_a_key_the_drive_uses_is_refused_by_name():
    with pytest.raises(ValueError, match="'w'.*shoulder"):
        ArmKeys({"shoulder": ("w", "f")}, reserved=("w", "a"))


def test_a_pair_needs_two_keys():
    with pytest.raises(ValueError, match="shoulder"):
        ArmKeys({"shoulder": ("r",)})


def test_held_reports_the_joints_that_move():
    assert ArmKeys(TABLE).moving({"f"}) == ["shoulder"]
