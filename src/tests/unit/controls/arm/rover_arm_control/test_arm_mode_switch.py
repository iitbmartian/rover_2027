"""The arm mode changes only to a mode on offer, and says why not."""

import pytest
from rover_arm_control.mode.arm_mode_switch import ArmModeSwitch

pytestmark = pytest.mark.unit


def test_a_mode_on_offer_is_taken():
    switch = ArmModeSwitch(("joint", "ik"), "joint")
    answer = switch.request("ik")
    assert (answer.success, answer.changed, answer.message) == (True, True, "arm mode ik")
    assert switch.mode == "ik"


def test_the_mode_in_use_is_already_there():
    switch = ArmModeSwitch(("joint", "ik"), "joint")
    answer = switch.request("joint")
    assert (answer.success, answer.changed) == (True, False)
    assert answer.message == "arm mode already joint"


def test_an_unknown_mode_is_refused_with_the_modes_on_offer_and_the_mode_stays():
    switch = ArmModeSwitch(("joint", "ik"), "joint")
    answer = switch.request("fly")
    assert (answer.success, answer.changed) == (False, False)
    assert answer.message == "unknown arm mode 'fly', not one of joint, ik"
    assert switch.mode == "joint"


def test_the_modes_keep_their_order():
    assert ArmModeSwitch(["joint", "ik"], "ik").modes == ("joint", "ik")


def test_a_start_mode_outside_the_modes_stops_the_start():
    with pytest.raises(ValueError, match="start mode 'cartesian' is not one of joint, ik"):
        ArmModeSwitch(("joint", "ik"), "cartesian")


def test_no_modes_stop_the_start():
    with pytest.raises(ValueError, match="no arm modes"):
        ArmModeSwitch((), "joint")
