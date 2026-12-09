"""What the teleop knows of the steering modes: only what mobility published."""

import pytest
from rover_teleop.mapping.learned_modes import LearnedModes

pytestmark = pytest.mark.unit

ROWS = (
    ("ackermann", "speed", "none", "yaw"),
    ("crab", "speed", "speed", "none"),
    ("spot", "none", "none", "spin"),
)
KNOWN = {"speed", "yaw", "spin", "aim"}


def learned(rows=ROWS):
    modes = LearnedModes(KNOWN)
    modes.learn(rows)
    return modes


def test_nothing_is_known_before_mobility_has_spoken():
    modes = LearnedModes(KNOWN)
    assert (modes.names, modes.by_number(1), modes.after("crab")) == ((), None, None)
    assert modes.roles("crab") == ("none", "none", "none")


def test_the_number_keys_pick_the_modes_in_the_published_order():
    modes = learned()
    assert [modes.by_number(i) for i in (1, 2, 3)] == ["ackermann", "crab", "spot"]
    assert modes.by_number(4) is None and modes.by_number(0) is None


def test_the_next_mode_wraps_round_and_starts_at_the_first_for_an_unknown_current():
    modes = learned()
    assert modes.after("ackermann") == "crab"
    assert modes.after("spot") == "ackermann"
    assert modes.after("") == "ackermann"


def test_the_roles_of_a_mode_are_what_was_published():
    assert learned().roles("spot") == ("none", "none", "spin")


def test_a_role_the_teleop_has_no_gain_for_counts_as_none_and_is_reported():
    modes = LearnedModes(KNOWN)
    unknown = modes.learn((("odd", "speed", "wiggle", "yaw"),))
    assert modes.roles("odd") == ("speed", "none", "yaw")
    assert unknown == ["wiggle"]


def test_a_later_list_replaces_the_earlier_one():
    modes = learned()
    modes.learn(ROWS[:1])
    assert modes.names == ("ackermann",)


@pytest.mark.parametrize(
    "key,mode",
    [("1", "ackermann"), ("KP_2", "crab"), ("3", "spot"), ("4", None), ("a", None), ("²", None)],
)
def test_a_number_key_names_a_mode_of_the_list(key, mode):
    assert learned().by_key(key) == mode
