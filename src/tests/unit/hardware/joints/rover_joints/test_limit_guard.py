"""LimitGuard: no steering duty into a pressed end stop, as the board's own rule has it."""

import pytest
from rover_joints.wheels.steering.limit_guard import NOT_REPORTED, LimitGuard

pytestmark = pytest.mark.unit


@pytest.mark.parametrize(
    "limit1, limit2, effort, cut",
    [
        (1, 0, -0.3, True),  # limit1 is the end stop of direction 0: a negative duty
        (1, 0, 0.3, False),
        (0, 1, 0.3, True),  # limit2 is the end stop of direction 1: a positive duty
        (0, 1, -0.3, False),
        (1, 1, 0.3, True),
        (1, 1, -0.3, True),
        (0, 0, 0.3, False),
        (0, 0, -0.3, False),
        (NOT_REPORTED, NOT_REPORTED, 0.3, False),
        (NOT_REPORTED, NOT_REPORTED, -0.3, False),
    ],
)
def test_a_duty_into_a_pressed_switch_is_cut(limit1, limit2, effort, cut):
    # the duty is the one the board gets, after cmd_sign; the node test has both signs
    sent, words = LimitGuard.apply(effort, limit1, limit2)
    assert (sent, bool(words)) == ((0.0 if cut else effort), cut)


def test_a_released_switch_lets_the_duty_through_at_once():
    assert LimitGuard.apply(-0.3, 1, 0)[0] == 0.0
    assert LimitGuard.apply(-0.3, 0, 0) == (-0.3, "")


def test_the_words_name_the_switch_and_the_direction():
    assert (
        "limit1" in LimitGuard.apply(-0.3, 1, 0)[1]
        and "negative" in LimitGuard.apply(-0.3, 1, 0)[1]
    )
    assert (
        "limit2" in LimitGuard.apply(0.3, 0, 1)[1] and "positive" in LimitGuard.apply(0.3, 0, 1)[1]
    )


def test_no_duty_is_no_cut():
    assert LimitGuard.apply(0.0, 1, 1) == (0.0, "")
