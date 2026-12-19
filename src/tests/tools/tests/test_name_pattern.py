"""NamePattern: `*` stands for one name segment in a contract name."""

import sys
from pathlib import Path

import pytest

sys.path.append(  # last: its params.py would hide tools/params
    str(Path(__file__).resolve().parents[2] / "support/rover_test_utils/rover_test_utils")
)
from name_pattern import NamePattern

pytestmark = pytest.mark.unit


@pytest.mark.parametrize(
    ("pattern", "name", "fits"),
    [
        ("can/fr/tx", "can/fr/tx", True),
        ("can/fr/tx", "can/fl/tx", False),
        ("can/*/tx", "can/fr/tx", True),
        ("can/*/tx", "/can/fr/tx", True),
        ("can/*/tx", "can/fr/rx", False),
        ("can/*/tx", "can/tx", False),
        ("can/*/tx", "can/a/b/tx", False),
        ("can/*", "can/a/b", False),
        ("can/*/tx", "can//tx", False),
        ("can_bus_*/set_boards", "can_bus_can0/set_boards", True),
        ("can_bus_*/set_boards", "can_bus_/set_boards", False),
        ("can_bus_*/set_boards", "can/set_boards", False),
        ("*_actuator", "fr_actuator", True),
        ("*_actuator", "fr_sensor", False),
    ],
)
def test_a_pattern_matches_an_exact_name(pattern, name, fits):
    assert NamePattern(pattern).matches(name) is fits


@pytest.mark.parametrize(
    ("a", "b", "could"),
    [
        ("can/fr/tx", "can/fr/tx", True),
        ("can/fr/tx", "can/fl/tx", False),
        ("can/*/tx", "can/fr/tx", True),
        ("can/fr/tx", "can/*/tx", True),
        ("can/*/tx", "can/*/tx", True),
        ("can/*/tx", "can/fr/rx", False),
        ("can/*/tx", "can/*/rx", False),
        ("can/*/tx", "can/tx", False),
        ("can/*", "can/*/tx", False),
        ("can/*/tx", "can/a/b/tx", False),
        ("hw/*/duty", "hw/drive/*/duty", False),
        ("a_*/x", "*_b/x", True),
        ("a_*/x", "b_*/x", False),
        ("a_*/x", "a_b*/x", True),
        ("*_a/x", "*_b/x", False),
        ("a_*/x", "a_b/x", True),
        ("a_*/x", "c/x", False),
    ],
)
def test_two_names_could_name_the_same_thing(a, b, could):
    assert NamePattern.could_match(a, b) is could
    assert NamePattern.could_match(b, a) is could


def test_a_name_is_a_pattern_when_it_holds_a_star():
    assert NamePattern.is_pattern("can/*/tx")
    assert not NamePattern.is_pattern("can/fr/tx")


@pytest.mark.parametrize(
    "name", ["can/fr/tx", "can/*/tx", "can_bus_*/set_boards", "*_actuator", "*/x", "can/*"]
)
def test_the_allowed_forms_have_no_problem(name):
    assert NamePattern(name).problem() is None


@pytest.mark.parametrize(
    ("name", "why"),
    [
        ("*", "whole name"),
        ("/*", "whole name"),
        ("can/**/tx", "more than one"),
        ("a*b/x", "middle"),
        ("can/a*b*", "more than one"),
        ("can/f*r/tx", "middle"),
    ],
)
def test_a_misplaced_star_says_why(name, why):
    assert why in NamePattern(name).problem()
