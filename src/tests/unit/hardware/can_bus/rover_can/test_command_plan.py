"""CommandPlanner and combine: what a control request addresses and the one answer it gets."""

import pytest
from rover_can_supervisor.control.command_plan import CommandPlanner, combine

pytestmark = pytest.mark.unit

BOARDS = {"can0": ("fr", "fl"), "can1": ("wrist", "elbow")}
PLANNER = CommandPlanner(BOARDS)


def asked(plan):
    return [(f.bus, f.boards) for f in plan.forwards]


@pytest.mark.parametrize("action", ["start", "stop", "restart"])
def test_nothing_named_addresses_the_whole_stack_of_every_bus(action):
    plan = PLANNER.plan(action, [], "")
    assert plan.error == ""
    assert asked(plan) == [("can0", ()), ("can1", ())]
    assert plan.whole == ("can0", "can1")


def test_a_bus_addresses_its_whole_stack():
    plan = PLANNER.plan("stop", [], "can1")
    assert asked(plan) == [("can1", ())]
    assert plan.whole == ("can1",)


def test_boards_go_to_the_manager_of_their_bus():
    plan = PLANNER.plan("stop", ["wrist", "fr"], "")
    assert asked(plan) == [("can0", ("fr",)), ("can1", ("wrist",))]
    assert plan.whole == ()


def test_boards_on_a_named_bus_must_be_there():
    plan = PLANNER.plan("stop", ["fr"], "can1")
    assert plan.error == "board fr is on can0, not on can1"
    assert plan.forwards == ()


def test_boards_on_the_named_bus_go_to_it():
    assert asked(PLANNER.plan("start", ["wrist"], "can1")) == [("can1", ("wrist",))]


@pytest.mark.parametrize(
    ("action", "boards", "bus", "error"),
    [
        ("pause", [], "", "action must be start, stop, restart or status, got pause"),
        ("stop", ["nobody"], "", "unknown board nobody, boards are fr, fl, wrist, elbow"),
        ("stop", [], "can9", "unknown bus can9, buses are can0, can1"),
    ],
)
def test_a_request_that_names_nothing_real_is_refused_with_the_reason(action, boards, bus, error):
    plan = PLANNER.plan(action, boards, bus)
    assert plan.error == error
    assert plan.forwards == ()


def test_status_is_planned_like_the_others():
    assert asked(PLANNER.plan("status", ["fr"], "")) == [("can0", ("fr",))]


def test_the_answer_is_one_line_per_bus_and_a_success_only_when_all_succeeded():
    ok, text = combine([("can0", True, "stop all done\n"), ("can1", True, "stop all done")])
    assert ok
    assert text == "can0: stop all done\ncan1: stop all done"
    failed, text = combine([("can0", True, "done"), ("can1", False, "the driver did not activate")])
    assert not failed
    assert text.splitlines()[1] == "can1: the driver did not activate"


def test_an_answer_of_nothing_is_a_failure():
    assert combine([]) == (False, "no bus to ask")
