"""CanSummary: one row per bus and board, a system row, and one overall row with its reason."""

import pytest
from rover_can_supervisor.status.can_summary import CanSummary
from rover_can_supervisor.status.readings import Report, SystemReading
from supervisor_readings import board, bus, health

pytestmark = pytest.mark.unit

SUMMARY = CanSummary("can_supervisor")


def rows(*buses, system=None, snapshot=""):
    return {
        r.name.removeprefix("can_supervisor: "): r for r in SUMMARY.rows(buses, system, snapshot)
    }


def test_all_ok_counts_buses_and_boards():
    found = rows(bus("can0", ["fr", "fl"]), bus("can1", ["wrist"]))
    assert found["overall"].level == "ok"
    assert found["overall"].message == "2 buses and 3 boards ok"
    assert found["bus can0"].message == "ok"
    assert found["board fr"].message == "healthy"


def test_the_overall_row_comes_last_and_the_system_row_before_it():
    names = [r.name for r in SUMMARY.rows([bus("can0", ["fr"])], SystemReading(), "")]
    assert names == [
        "can_supervisor: bus can0",
        "can_supervisor: board fr",
        "can_supervisor: system",
        "can_supervisor: overall",
    ]


@pytest.mark.parametrize(
    ("state", "level", "phrase"),
    [
        ("inactive", "warn", "driver inactive"),
        ("unconfigured", "warn", "driver unconfigured"),
        ("no answer", "error", "driver not answering"),
        ("finalized", "error", "driver finalized"),
        ("waiting", "warn", "driver state not read yet"),
    ],
)
def test_a_driver_that_is_not_active(state, level, phrase):
    found = rows(bus("can1", ["wrist"], driver_state=state))
    assert found["bus can1"].level == level
    assert found["overall"].message == f"can1: {phrase}"


def test_the_keeper_note_stands_beside_the_driver_state():
    found = rows(bus("can1", driver_state="inactive", note="stopped by command"))
    assert found["overall"].message == "can1: driver inactive (stopped by command)"


def test_a_silent_manager_is_an_error_and_its_boards_are_unknown():
    found = rows(bus("can0", ["fr"], manager="silent", health=None))
    assert found["bus can0"].level == "error"
    assert found["overall"].message == "can0: manager silent"
    assert found["board fr"].level == "warn"
    assert found["board fr"].message == "unknown: manager silent"


def test_a_manager_not_launched_is_not_a_problem():
    found = rows(bus("can0", ["fr"], manager="off", health=None))
    assert found["overall"].level == "warn"  # the boards are unknown, nothing judges them
    assert found["overall"].message == "can0: boards unknown, no manager"


def test_a_lost_board_is_named_with_its_time():
    lost = board("wrist", "lost", in_state=3.2, reason="no frame for 1 s")
    found = rows(bus("can1", ["wrist"], health=health(lost), driver_state="inactive"))
    assert found["overall"].level == "error"
    assert found["overall"].message == "can1: driver inactive; board wrist lost for 3 s"
    assert found["board wrist"].message == "lost: no frame for 1 s"


@pytest.mark.parametrize(
    ("state", "level"),
    [
        ("healthy", "ok"),
        ("stopped", "ok"),
        ("unknown", "warn"),
        ("unhealthy", "error"),
        ("lost", "error"),
    ],
)
def test_board_levels(state, level):
    found = rows(bus("can0", ["fr"], health=health(board("fr", state))))
    assert found["board fr"].level == level


def test_a_stopped_board_is_not_a_problem():
    found = rows(bus("can0", ["fr"], health=health(board("fr", "stopped"))))
    assert found["overall"].message == "1 bus and 1 board ok"


def test_a_board_missing_from_the_report_is_unknown():
    found = rows(bus("can0", ["fr", "fl"], health=health(board("fr"))))
    assert found["board fl"].message == "unknown: not in the manager's report"
    assert found["overall"].message == "can0: board fl unknown"


@pytest.mark.parametrize(
    ("given", "level", "phrase"),
    [
        ({"connected": False, "bus_state": "not connected"}, "error", "not connected"),
        ({"bus_state": "bus off"}, "error", "bus off"),
        ({"bus_state": "error passive"}, "warn", "bus error passive"),
        ({"driver_alive": False}, "error", "driver sends no diagnostics"),
    ],
)
def test_bus_states_of_the_manager(given, level, phrase):
    found = rows(bus("can0", health=health(**given)))
    assert found["bus can0"].level == level
    assert found["overall"].message == f"can0: {phrase}"


def test_a_driver_that_is_not_active_does_not_also_report_missing_diagnostics():
    found = rows(bus("can0", driver_state="inactive", health=health(driver_alive=False)))
    assert found["overall"].message == "can0: driver inactive"


def test_collector_reports_raise_the_level_and_add_their_values():
    report = Report(
        "warn", "bitrate 250000, configs say 500000: run setup_can.sh", {"iface_bitrate": "250000"}
    )
    found = rows(bus("can0", ["fr"], reports=(report,)))
    assert found["bus can0"].level == "warn"
    assert found["bus can0"].values["iface_bitrate"] == "250000"
    assert found["overall"].message == "can0: bitrate 250000, configs say 500000: run setup_can.sh"


def test_board_details_add_values_and_warnings():
    slow = board(
        "fl", extra_level="warn", extra_text="rate 20 of 50 Hz", extra_values={"sensors_rate": "20"}
    )
    found = rows(bus("can0", ["fl"], health=health(slow)))
    assert found["board fl"].level == "warn"
    assert found["board fl"].values["sensors_rate"] == "20"
    assert found["overall"].message == "can0: board fl rate 20 of 50 Hz"


def test_a_board_that_restarted_with_an_under_voltage_is_a_named_finding():
    restarted = board("fr", restarts_recent=2)
    system = SystemReading(under_voltage=True, reports=(Report("error", "under-voltage now"),))
    found = rows(bus("can0", ["fr"], health=health(restarted)), system=system)
    assert "board fr restarted 2 times with under-voltage flagged: check the supply" in (
        found["overall"].message
    )


def test_a_restart_without_an_under_voltage_is_no_finding():
    found = rows(
        bus("can0", ["fr"], health=health(board("fr", restarts_recent=1))), system=SystemReading()
    )
    assert found["overall"].message == "1 bus and 1 board ok"


def test_the_system_row_shows_its_reports():
    system = SystemReading(reports=(Report("warn", "soc 82 C", {"soc_temperature": "82"}),))
    found = rows(bus("can0"), system=system)
    assert found["system"].level == "warn"
    assert found["system"].values["soc_temperature"] == "82"
    assert found["overall"].message == "system: soc 82 C"


def test_the_snapshot_path_is_named_while_something_is_wrong():
    lost = health(board("fr", "lost", in_state=2.0))
    found = rows(bus("can0", ["fr"], health=lost), snapshot="/tmp/snap1")
    assert found["overall"].message.endswith("; snapshot /tmp/snap1")
    assert found["overall"].values["snapshot"] == "/tmp/snap1"
    ok = rows(bus("can0", ["fr"]), snapshot="/tmp/snap1")
    assert "snapshot" not in ok["overall"].message
