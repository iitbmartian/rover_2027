"""BusTracker: what a bus shows at a time, with a fake clock."""

import pytest
from rover_can_supervisor.bus_watch import BusWatch
from rover_can_supervisor.status.bus_tracker import BusTracker
from supervisor_readings import board, health

pytestmark = pytest.mark.unit

WATCH = BusWatch(
    bus="can0",
    interface="can0",
    driver="can_bus_can0",
    manager="can_manager_can0",
    boards=("fr", "fl"),
    health_topic="can/can0/health",
    get_state_service="can_bus_can0/get_state",
    change_state_service="can_bus_can0/change_state",
    control_service="can/can0/control",
)


def tracker(manager_expected=True):
    return BusTracker(
        WATCH,
        manager_timeout=3.0,
        state_timeout=2.0,
        start=100.0,
        manager_expected=manager_expected,
    )


def test_before_anything_arrives_the_bus_is_waiting():
    now = 100.5
    reading = tracker().reading(now)
    assert (reading.driver_state, reading.manager, reading.health) == ("waiting", "waiting", None)


def test_nothing_arriving_for_long_is_no_answer_and_silent():
    reading = tracker().reading(103.1)
    assert (reading.driver_state, reading.manager) == ("no answer", "silent")


def test_a_driver_state_holds_until_the_timeout():
    track = tracker()
    track.take_driver_state("active", 101.0)
    assert track.reading(102.9).driver_state == "active"
    assert track.reading(103.1).driver_state == "no answer"


def test_the_manager_is_alive_while_its_health_arrives():
    track = tracker()
    track.take_health(health(board("fr")), 101.0)
    assert track.reading(103.9).manager == "alive"
    assert track.reading(103.9).health is not None
    silent = track.reading(104.1)
    assert (silent.manager, silent.health) == ("silent", None)


def test_a_new_report_brings_the_manager_back():
    track = tracker()
    track.take_health(health(), 101.0)
    assert track.reading(110.0).manager == "silent"
    track.take_health(health(), 110.0)
    assert track.reading(110.5).manager == "alive"


def test_a_manager_that_is_not_expected_is_off():
    reading = tracker(manager_expected=False).reading(120.0)
    assert (reading.manager, reading.health) == ("off", None)


def test_the_driver_is_confirmed_when_the_manager_sees_its_diagnostics():
    track = tracker()
    assert not track.confirmed(101.0)
    track.take_health(health(driver_alive=False), 101.0)
    assert not track.confirmed(101.5)
    track.take_health(health(driver_alive=True), 102.0)
    assert track.confirmed(102.5)


def test_without_a_manager_the_driver_is_confirmed_by_itself():
    assert tracker(manager_expected=False).confirmed(100.0)


def test_the_state_time_tells_when_the_driver_last_answered():
    track = tracker()
    assert track.state_time == float("-inf")
    track.take_driver_state("inactive", 101.5)
    assert track.state_time == 101.5


def test_the_reading_carries_the_expected_boards_and_the_note():
    reading = tracker().reading(100.1, note="bringing up")
    assert reading.boards == ("fr", "fl")
    assert (reading.bus, reading.interface, reading.note) == ("can0", "can0", "bringing up")
