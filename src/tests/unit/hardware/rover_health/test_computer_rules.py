"""The computer verdict: silent, under-voltage, throttled and hot, a row for each computer."""

import math

import pytest
from rover_health.rules.computer_rules import (
    ComputerFacts,
    ComputerLimits,
    ComputerReading,
    ComputerRules,
)
from rover_health.rules.limit_band import LimitBand
from rover_health.rules.verdict import ERROR, OK, WARN

pytestmark = pytest.mark.unit

LIMITS = ComputerLimits(cpu_temperature=LimitBand(70.0, 80.0, 3.0), silent_timeout=5.0)


def reading(**changes):
    values = {
        "cpu_temperature": 51.5, "throttled": False, "under_voltage": False,
        "under_voltage_since_boot": False, "load_1m": 0.5, "memory_used": 0.25,
        "disk_used": 0.4, "uptime": 1000.0,
    }  # fmt: skip
    values.update(changes)
    return ComputerReading(**values)


def seen(name="pi", age=0.5, **changes):
    return ComputerFacts(name, reading(**changes), age)


def judge(*computers, rules=None):
    return (rules or ComputerRules(LIMITS)).judge(list(computers))


def test_a_healthy_computer_is_ok_and_has_a_row_of_its_own():
    rows = judge(seen())
    assert [(r.name, r.level) for r in rows] == [
        ("health/computers", OK),
        ("health/computers/pi", OK),
    ]
    assert rows[0].values["state"] == "ok"
    assert rows[1].values["cpu_temperature"] == "51.5"


def test_a_computer_that_never_published_is_silent():
    rows = judge(ComputerFacts("pi", None, math.inf))
    assert (rows[0].level, rows[0].values["state"]) == (ERROR, "silent")
    assert "never" in rows[1].message


def test_a_computer_that_stopped_publishing_is_silent_and_the_message_says_for_how_long():
    rows = judge(seen(age=9.0))
    assert (rows[0].level, rows[0].values["state"]) == (ERROR, "silent")
    assert "9.0 s" in rows[1].message


def test_a_hot_cpu_warns_then_errors_and_clears_past_the_margin():
    rules = ComputerRules(LIMITS)
    assert judge(seen(cpu_temperature=72.0), rules=rules)[0].level == WARN
    assert judge(seen(cpu_temperature=68.0), rules=rules)[0].level == WARN
    assert judge(seen(cpu_temperature=85.0), rules=rules)[0].level == ERROR
    assert judge(seen(cpu_temperature=60.0), rules=rules)[0].level == OK


def test_a_throttled_computer_warns():
    top = judge(seen(throttled=True))[0]
    assert (top.level, top.values["state"]) == (WARN, "throttled")


def test_an_under_voltage_now_is_an_error_and_one_since_boot_is_a_warning():
    now = judge(seen(under_voltage=True, under_voltage_since_boot=True))[0]
    assert (now.level, now.values["state"]) == (ERROR, "under_voltage")
    earlier = judge(seen(under_voltage_since_boot=True))[0]
    assert (earlier.level, earlier.values["state"]) == (WARN, "under_voltage")
    assert "since boot" in earlier.message


def test_the_worst_level_names_the_state_and_every_reason_is_kept():
    top = judge(seen(throttled=True, under_voltage=True))[0]
    assert top.values["state"] == "under_voltage"
    assert "throttled" in top.message


def test_a_cpu_temperature_that_is_not_a_number_is_shown_as_not_available_and_not_judged():
    rows = judge(seen(cpu_temperature=math.nan))
    assert rows[0].level == OK
    assert rows[1].values["cpu_temperature"] == "not_available"


def test_two_computers_get_two_rows_and_the_domain_takes_the_worst():
    rows = judge(seen("pi"), seen("jetson", cpu_temperature=85.0))
    assert [r.name for r in rows] == [
        "health/computers", "health/computers/pi", "health/computers/jetson",
    ]  # fmt: skip
    assert (rows[0].level, rows[0].values["state"]) == (ERROR, "hot")
    assert "jetson" in rows[0].message


def test_each_computer_keeps_its_own_hysteresis():
    rules = ComputerRules(LIMITS)
    judge(seen("pi", cpu_temperature=72.0), seen("jetson", cpu_temperature=50.0), rules=rules)
    rows = judge(
        seen("pi", cpu_temperature=68.0), seen("jetson", cpu_temperature=68.0), rules=rules
    )
    assert [r.level for r in rows[1:]] == [WARN, OK]


def test_the_memory_disk_and_load_are_shown_and_not_judged():
    row = judge(seen(memory_used=0.99, disk_used=0.99, load_1m=40.0))[1]
    assert row.level == OK
    assert (row.values["memory_used"], row.values["disk_used"], row.values["load_1m"]) == (
        "0.99",
        "0.99",
        "40.00",
    )


def test_no_watched_computer_is_a_domain_that_is_ok_and_says_nothing_is_watched():
    rows = judge()
    assert len(rows) == 1 and rows[0].level == OK
    assert "no computer" in rows[0].message
