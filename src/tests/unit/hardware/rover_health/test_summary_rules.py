"""The summary: the worst level of the domains, and what a domain that is not running shows."""

import pytest
from rover_health.rules.summary_rules import (
    CanFacts,
    CanVerdict,
    DomainFacts,
    SummaryLimits,
    SummaryRules,
)
from rover_health.rules.verdict import ERROR, OK, STALE, WARN

pytestmark = pytest.mark.unit

LIMITS = SummaryLimits(required=("power", "computers"), summary_timeout=5.0)


def domain(name, level=OK, state="ok", message="fine", age=0.5):
    return DomainFacts(name, level, state, message, age)


def silent(name):
    return DomainFacts(name, None, "", "", float("inf"))


def judge(*domains):
    return SummaryRules(LIMITS).judge(list(domains))


def by_name(rows):
    return {r.name: r for r in rows}


def test_all_domains_ok_is_ok_and_there_is_one_row_for_each_domain():
    rows = judge(domain("power"), domain("computers"), domain("mobility"))
    assert rows[0].name == "health/summary" and rows[0].level == OK
    assert [r.name for r in rows[1:]] == [
        "health/summary/power", "health/summary/computers", "health/summary/mobility",
    ]  # fmt: skip


def test_the_worst_level_names_the_state_and_the_domain():
    rows = judge(
        domain("power", WARN, "low_battery", "pack voltage 22.0 V"),
        domain("computers", ERROR, "hot", "pi: cpu 85 degC"),
    )
    assert (rows[0].level, rows[0].values["state"]) == (ERROR, "computers:hot")
    assert "pi: cpu 85 degC" in rows[0].message and "pack voltage" in rows[0].message


def test_each_domain_row_keeps_the_state_and_message_of_its_source():
    row = by_name(
        judge(domain("power", WARN, "humid", "box humidity 90 %RH"), domain("computers"))
    )["health/summary/power"]
    assert (row.level, row.values["state"], row.message) == (WARN, "humid", "box humidity 90 %RH")


def test_a_required_domain_that_never_published_is_an_error():
    rows = judge(silent("power"), domain("computers"))
    assert (rows[0].level, rows[0].values["state"]) == (ERROR, "power:silent")


def test_a_required_domain_that_stopped_is_an_error_after_the_timeout():
    assert judge(domain("power", age=9.0), domain("computers"))[0].level == ERROR
    assert judge(domain("power", age=4.0), domain("computers"))[0].level == OK


def test_an_optional_domain_that_is_not_running_is_stale_and_does_not_count():
    rows = judge(domain("power"), domain("computers"), silent("mobility"))
    assert rows[0].level == OK
    row = by_name(rows)["health/summary/mobility"]
    assert (row.level, row.message) == (STALE, "not running")


def test_an_optional_domain_that_runs_and_is_bad_counts():
    rows = judge(
        domain("power"), domain("computers"), domain("mobility", ERROR, "no_feedback", "x")
    )
    assert (rows[0].level, rows[0].values["state"]) == (ERROR, "mobility:no_feedback")


def test_the_top_message_lists_the_domains_when_all_is_well():
    assert "power" in judge(domain("power"), domain("computers"))[0].message


def test_a_summary_with_no_domain_at_all_is_an_error_that_says_so():
    assert judge()[0].level == ERROR


def can(**changes):
    values = {
        "connected": True, "bus_state": "ok", "driver_alive": True,
        "boards": (("fl", 1, ""), ("fr", 1, "")),
    }  # fmt: skip
    values.update(changes)
    return CanFacts(**values)


def test_a_bus_that_is_connected_and_ok_with_healthy_boards_is_ok():
    verdict = CanVerdict.of(can())
    assert (verdict.level, verdict.state) == (OK, "ok")


@pytest.mark.parametrize(
    "changes, word",
    [
        ({"connected": False, "bus_state": "not connected"}, "not connected"),
        ({"bus_state": "bus off"}, "bus off"),
        ({"driver_alive": False}, "driver"),
        ({"boards": (("fl", 1, ""), ("fr", 3, "no frames"))}, "fr"),
        ({"boards": (("fl", 2, "heartbeat missing"),)}, "heartbeat missing"),
    ],
)
def test_a_bus_problem_is_an_error_that_names_the_cause(changes, word):
    verdict = CanVerdict.of(can(**changes))
    assert verdict.level == ERROR and word in verdict.reason


def test_a_board_stopped_by_command_or_not_judged_yet_is_not_an_error():
    verdict = CanVerdict.of(can(boards=(("fl", 4, "stopped"), ("fr", 0, ""))))
    assert verdict.level == OK


@pytest.mark.parametrize("state", ["error warning", "error passive"])
def test_a_bus_that_still_runs_with_errors_warns_as_the_can_supervisor_does(state):
    verdict = CanVerdict.of(can(bus_state=state))
    assert (verdict.level, verdict.state) == (WARN, "bus_warning")
    assert state in verdict.reason


def test_a_manager_that_is_not_connected_is_reported_once_not_also_as_a_bus_error():
    verdict = CanVerdict.of(can(connected=False, bus_state="not connected"))
    assert verdict.state == "not_connected"
    assert verdict.reason.count("not connected") == 1
