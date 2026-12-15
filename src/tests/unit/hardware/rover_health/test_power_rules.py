"""The power verdict: each state, the order when several apply, and what is not judged."""

import math

import pytest
from rover_health.rules.limit_band import LimitBand
from rover_health.rules.power_facts import BatteryFacts, BoxFacts, PowerFacts, PowerLimits
from rover_health.rules.power_rules import PowerRules
from rover_health.rules.verdict import ERROR, OK, WARN

pytestmark = pytest.mark.unit

LIMITS = PowerLimits(
    voltage=LimitBand(22.5, 21.5, 0.3, low=True),
    soc=LimitBand(0.25, 0.15, 0.03, low=True),
    cell_gap=LimitBand(0.10, margin=0.02),
    cell_temperature=LimitBand(45.0, 60.0, 3.0),
    box_temperature=LimitBand(50.0, 65.0, 3.0),
    humidity=LimitBand(85.0, margin=5.0),
    packet_timeout=3.0,
    bms_timeout=10.0,
    bms_start_grace=20.0,
)


def battery(**changes):
    values = {
        "voltage": 24.6, "current": 3.2, "soc": 0.8,
        "cell_voltages": (4.10, 4.11, 4.10, 4.12, 4.11, 4.10),
        "cell_temperatures": (31.0, 29.0), "charge_mos": 1, "discharge_mos": 1, "bms_age": 0.4,
    }  # fmt: skip
    values.update(changes)
    return BatteryFacts(**values)


def box(**changes):
    values = {
        "temperature": 27.0, "humidity": 55.0, "uptime": 3600, "buzzer_alarm": 0,
        "wifi_rssi": -61, "link_loss": 0.0,
    }  # fmt: skip
    values.update(changes)
    return BoxFacts(**values)


def facts(age=0.5, **changes):
    battery_changes = {k: v for k, v in changes.items() if k in battery().__dict__}
    box_changes = {k: v for k, v in changes.items() if k in box().__dict__}
    return PowerFacts(battery(**battery_changes), box(**box_changes), age)


def top(rows):
    return rows[0]


def judge(facts_, rules=None):
    return (rules or PowerRules(LIMITS)).judge(facts_)


def test_all_readings_inside_the_limits_are_ok():
    row = top(judge(facts()))
    assert (row.name, row.level, row.values["state"]) == ("health/power", OK, "ok")


def test_the_rows_are_the_domain_then_the_battery_the_box_and_the_link():
    names = [r.name for r in judge(facts())]
    assert names == [
        "health/power", "health/power/battery", "health/power/power_box", "health/power/link",
    ]  # fmt: skip


def test_the_battery_row_shows_the_numbers_and_the_link_row_the_buzzer_and_loss():
    rows = {r.name: r for r in judge(facts(buzzer_alarm=1, link_loss=0.25))}
    assert rows["health/power/battery"].values["voltage"] == "24.6"
    assert rows["health/power/battery"].values["soc"] == "0.80"
    assert rows["health/power/link"].values["buzzer_alarm"] == "1"
    assert rows["health/power/link"].values["link_loss"] == "0.25"


def test_no_packet_ever_is_link_lost():
    row = top(judge(PowerFacts(None, None, math.inf)))
    assert (row.level, row.values["state"]) == (ERROR, "link_lost")
    assert "never" in row.message


def test_a_packet_older_than_the_timeout_is_link_lost_and_says_how_old():
    row = top(judge(facts(age=12.0)))
    assert (row.level, row.values["state"]) == (ERROR, "link_lost")
    assert "12.0 s" in row.message


def test_a_lost_link_hides_the_stale_readings_of_the_battery():
    rows = judge(facts(age=12.0, voltage=10.0))
    assert top(rows).values["state"] == "link_lost"
    battery_row = next(r for r in rows if r.name.endswith("battery"))
    assert battery_row.values["voltage"] == "stale"


def test_the_bms_that_never_answered_is_silent_once_the_start_grace_has_passed():
    row = top(judge(facts(bms_age=-1.0, uptime=60)))
    assert (row.level, row.values["state"]) == (ERROR, "bms_silent")


def test_the_bms_is_not_judged_silent_during_the_start_grace():
    row = top(judge(facts(bms_age=-1.0, uptime=5, voltage=math.nan, soc=math.nan)))
    assert (row.level, row.values["state"]) == (OK, "ok")


def test_a_bms_that_stopped_answering_is_silent_after_the_bms_timeout():
    assert top(judge(facts(bms_age=11.0))).values["state"] == "bms_silent"
    assert top(judge(facts(bms_age=9.0))).values["state"] == "ok"


def test_a_silent_bms_hides_its_old_values_so_they_are_not_judged():
    row = top(judge(facts(bms_age=30.0, voltage=10.0, soc=0.01)))
    assert row.values["state"] == "bms_silent"
    assert "low_battery" not in row.message and "voltage" not in row.message


def test_a_mosfet_that_is_off_is_a_bms_fault_that_names_it():
    row = top(judge(facts(discharge_mos=0)))
    assert (row.level, row.values["state"]) == (ERROR, "bms_fault")
    assert "discharge" in row.message


def test_a_mosfet_that_is_not_known_is_not_a_fault():
    assert top(judge(facts(charge_mos=-1, discharge_mos=-1))).values["state"] == "ok"


def test_a_low_voltage_warns_then_errors():
    warn = top(judge(facts(voltage=22.0)))
    assert (warn.level, warn.values["state"]) == (WARN, "low_battery")
    assert top(judge(facts(voltage=21.0))).level == ERROR


def test_a_low_charge_is_a_low_battery_and_the_reason_names_it():
    row = top(judge(facts(soc=0.2)))
    assert (row.level, row.values["state"]) == (WARN, "low_battery")
    assert "charge" in row.message


def test_a_low_battery_clears_only_past_the_margin():
    rules = PowerRules(LIMITS)
    assert top(judge(facts(voltage=22.0), rules)).level == WARN
    assert top(judge(facts(voltage=22.6), rules)).level == WARN  # over the limit, inside the margin
    assert top(judge(facts(voltage=22.9), rules)).level == OK


def test_a_cell_gap_over_the_limit_is_cell_imbalance():
    row = top(judge(facts(cell_voltages=(4.20, 4.00, 4.10, 4.10, 4.10, 4.10))))
    assert (row.level, row.values["state"]) == (WARN, "cell_imbalance")
    assert "0.20" in row.message


def test_a_hot_cell_and_a_hot_box_are_both_hot():
    assert top(judge(facts(cell_temperatures=(50.0, 29.0)))).values["state"] == "hot"
    assert top(judge(facts(temperature=70.0))).values["state"] == "hot"
    assert top(judge(facts(temperature=70.0))).level == ERROR


def test_a_humid_box_warns():
    row = top(judge(facts(humidity=90.0)))
    assert (row.level, row.values["state"]) == (WARN, "humid")


def test_the_worst_level_names_the_state_before_the_order_does():
    row = top(judge(facts(voltage=22.0, temperature=70.0)))  # low battery warn, hot error
    assert (row.level, row.values["state"]) == (ERROR, "hot")


def test_at_the_same_level_the_order_of_the_issue_decides_and_every_reason_is_kept():
    row = top(judge(facts(voltage=22.0, humidity=90.0)))
    assert row.values["state"] == "low_battery"
    assert "humid" in row.message and "voltage" in row.message


def test_the_sub_rows_carry_the_level_of_their_own_part():
    rows = {r.name: r for r in judge(facts(humidity=90.0))}
    assert rows["health/power/power_box"].level == WARN
    assert rows["health/power/battery"].level == OK


def test_a_reading_that_is_not_a_number_is_shown_as_not_available_and_not_judged():
    rows = judge(facts(temperature=math.nan, humidity=math.nan))
    assert top(rows).values["state"] == "ok"
    box_row = next(r for r in rows if r.name.endswith("power_box"))
    assert box_row.values["temperature"] == "not_available"


def test_cell_temperatures_the_bms_did_not_send_are_skipped():
    assert top(judge(facts(cell_temperatures=(math.nan, math.nan)))).values["state"] == "ok"


def test_the_buzzer_alarm_is_reported_in_the_reason_when_it_sounds():
    row = top(judge(facts(voltage=21.0, buzzer_alarm=1)))
    assert "buzzer" in row.message
