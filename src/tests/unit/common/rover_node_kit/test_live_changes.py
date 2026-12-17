"""Checks, the whole-change table, the restart burst, the wait for a zero and the restart order."""

import math

import pytest
from rover_node_kit.node.live_changes import (
    LIVE,
    RESTART,
    Checks,
    ParameterTable,
    RestartBurst,
    RestartRun,
    ZeroWait,
)

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf, -1.0, 0.0, "1", True, None])
def test_a_number_above_zero_refuses_what_is_not_one(value):
    assert Checks.number("rate", above=0.0)(value)


def test_a_number_in_range_passes_and_a_refusal_names_the_parameter():
    check = Checks.number("max_duty", above=0.0, at_most=1.0)
    assert check(0.9) == "" and check(1) == ""
    assert check(1.5).startswith("max_duty:")


@pytest.mark.parametrize("value", [True, 1.5, "1", 0, 11])
def test_a_whole_number_refuses_a_bool_a_float_and_a_value_out_of_range(value):
    assert Checks.whole("depth", 1, 10)(value)


def test_flag_one_of_and_sign():
    assert Checks.flag("on")(True) == "" and Checks.flag("on")(1)
    assert Checks.one_of("m", ("a", "b"))("a") == "" and Checks.one_of("m", ("a", "b"))("c")
    assert Checks.sign("s")(-1.0) == "" and Checks.sign("s")(0.5) and Checks.sign("s")(math.nan)


@pytest.mark.parametrize("value", ["hw/{w}/command", "/hw/{w}/state", "a_b/{w}"])
def test_a_topic_with_the_place_of_the_wheel_passes(value):
    assert Checks.topic("t", needs="{w}")(value) == ""


@pytest.mark.parametrize("value", ["", "hw//{w}", "hw/{w}/", "1hw/{w}", "hw/x", "hw/{w} a", 3])
def test_a_bad_topic_is_refused(value):
    assert Checks.topic("t", needs="{w}")(value)


def table():
    rows = {
        "start": (LIVE, Checks.number("start", at_least=0.0)),
        "stop": (LIVE, Checks.number("stop", at_least=0.0)),
        "depth": (RESTART, Checks.whole("depth", 1, 10)),
    }
    return ParameterTable(rows, lambda v: "stop above start" if v["stop"] > v["start"] else "")


CURRENT = {"start": 0.01, "stop": 0.005, "depth": 5}


def test_a_change_is_checked_as_a_whole_and_the_pair_is_judged_with_the_current_value():
    assert table().refusal({"stop": 0.002}, CURRENT) == ""
    assert table().refusal({"start": 0.001}, CURRENT) == "stop above start"
    assert table().refusal({"stop": 0.5, "start": 1.0}, CURRENT) == ""


def test_one_bad_value_refuses_the_whole_change():
    why = table().refusal({"start": 0.5, "depth": 99}, CURRENT)
    assert why.startswith("depth:")


def test_an_unknown_name_is_refused_but_use_sim_time_passes():
    assert "is not a parameter" in table().refusal({"speed": 1.0}, CURRENT)
    assert table().refusal({"use_sim_time": True}, CURRENT) == ""


def test_split_gives_the_live_values_that_changed_and_whether_a_restart_value_did():
    live, restart = table().split({"start": 0.02, "depth": 5}, CURRENT)
    assert live == {"start": 0.02} and not restart
    live, restart = table().split({"start": 0.01, "depth": 6}, CURRENT)
    assert live == {} and restart


class FakePort:
    def __init__(self):
        self.calls = []
        self.fire = None

    def start(self, delay, callback):
        self.calls.append(("start", delay))
        self.fire = callback
        return "timer"

    def reset(self, timer, delay):
        self.calls.append(("reset", delay))

    def cancel(self, timer):
        self.calls.append(("cancel",))


def test_two_changes_inside_the_delay_give_one_restart():
    port, runs = FakePort(), []
    burst = RestartBurst(0.5, port, lambda: runs.append(1))
    burst.request()
    burst.request()
    assert port.calls == [("start", 0.5)] and runs == []
    port.fire()
    assert runs == [1] and not burst.armed
    port.fire()  # a stale firing
    assert runs == [1]


def test_a_change_after_the_restart_arms_the_same_timer_with_the_new_delay():
    port, runs = FakePort(), []
    burst = RestartBurst(0.5, port, lambda: runs.append(1))
    burst.request()
    port.fire()
    burst.delay = 0.1
    burst.request()
    port.fire()
    assert runs == [1, 1]
    assert port.calls == [("start", 0.5), ("cancel",), ("reset", 0.1), ("cancel",)]


def test_a_zero_command_ends_the_wait_and_goes_on_itself():
    wait = ZeroWait()
    assert wait.passes(False) and wait.passes(True)
    wait.begin()
    assert [wait.passes(False), wait.passes(True), wait.passes(False)] == [False, True, True]


def test_a_restart_stops_first_then_waits_then_rebuilds():
    order, wait = [], ZeroWait()
    run = RestartRun(
        lambda: order.append(("stop", wait.waiting)),
        lambda: order.append(("rebuild", wait.waiting)),
        wait,
    )
    assert run.run() == ""
    assert order == [("stop", False), ("rebuild", True)]
    assert wait.waiting and run.count == 1


def test_a_failed_rebuild_reports_the_reason_and_keeps_waiting():
    def broken():
        raise ValueError("parameter depth: 0 is not in 1 to 10")

    wait = ZeroWait()
    run = RestartRun(lambda: None, broken, wait)
    assert "depth" in run.run()
    assert wait.waiting and not wait.passes(False)
    assert run.run() and wait.waiting
