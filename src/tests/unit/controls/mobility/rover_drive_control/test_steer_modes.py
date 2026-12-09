"""The steering modes of the drive: the registry that lists them, the switch that changes them."""

import pytest
from rover_drive_control.steering.mode_switch import ModeSwitch
from rover_drive_control.steering.steer_mode_registry import SteerModeRegistry

pytestmark = pytest.mark.unit

SOLVER_MODES = ("ackermann", "crab", "spot", "explicit")
ROLES = {
    "ackermann": ["speed", "none", "yaw"],
    "crab": ["speed", "speed", "none"],
    "spot": ["none", "none", "spin"],
    "explicit": ["speed", "none", "aim"],
}


class FakeSolver:
    """What ModeSwitch needs of the steering solver."""

    def __init__(self, mode="ackermann"):
        self.mode = mode

    def set_mode(self, name):
        if name not in SOLVER_MODES:
            raise ValueError(f"unknown steer mode '{name}'")
        self.mode = name


def registry(order=SOLVER_MODES, roles=None):
    return SteerModeRegistry.from_settings(order, ROLES if roles is None else roles, SOLVER_MODES)


def test_the_modes_keep_the_order_of_the_settings():
    assert registry(["crab", "ackermann"]).names == ("crab", "ackermann")


def test_a_mode_lists_what_each_axis_of_the_operator_does():
    assert registry().roles("crab") == ("speed", "speed", "none")
    assert registry().roles("explicit") == ("speed", "none", "aim")


def test_the_rows_carry_the_name_and_the_three_roles_in_order():
    assert registry(["spot"]).rows() == (("spot", "none", "none", "spin"),)


def test_a_name_is_taken_in_any_case_and_with_spaces():
    assert registry().canonical("  Crab ") == "crab"


def test_an_unknown_mode_is_refused_and_the_message_lists_the_known_ones():
    with pytest.raises(ValueError, match="unknown steer mode 'fly'.*ackermann"):
        registry().canonical("fly")


@pytest.mark.parametrize(
    "order,roles,match",
    [
        ([], ROLES, "modes"),
        (["crab", "crab"], ROLES, "twice"),
        (["flying"], {"flying": ["speed", "none", "yaw"]}, "flying"),
        (["crab"], {}, "mode_map.crab"),
        (["crab"], {"crab": ["speed", "none"]}, "mode_map.crab"),
        (["crab"], {"crab": ["speed", "none", "dance"]}, "dance"),
    ],
)
def test_a_setting_that_cannot_work_stops_the_start(order, roles, match):
    with pytest.raises(ValueError, match=match):
        registry(order, roles)


def test_a_known_mode_is_switched_and_the_answer_says_so():
    solver = FakeSolver()
    answer = ModeSwitch(solver, registry()).request("crab")
    assert (answer.success, answer.changed, solver.mode) == (True, True, "crab")
    assert "crab" in answer.message


def test_the_mode_already_in_use_is_an_answer_without_a_change():
    solver = FakeSolver("spot")
    answer = ModeSwitch(solver, registry()).request("spot")
    assert (answer.success, answer.changed, solver.mode) == (True, False, "spot")


def test_an_unknown_mode_is_refused_and_the_solver_keeps_its_mode():
    solver = FakeSolver("crab")
    answer = ModeSwitch(solver, registry()).request("fly")
    assert (answer.success, answer.changed, solver.mode) == (False, False, "crab")
    assert "unknown steer mode 'fly'" in answer.message


def test_a_mode_the_solver_knows_but_the_registry_leaves_out_is_refused():
    solver = FakeSolver()
    answer = ModeSwitch(solver, registry(["ackermann", "crab"])).request("spot")
    assert (answer.success, solver.mode) == (False, "ackermann")
