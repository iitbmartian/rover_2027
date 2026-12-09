"""CanSupervisor: trackers, keepers and the planner as one object, driven with a fake clock."""

import pytest
from rover_can_supervisor.bus_watch import BusWatch
from rover_can_supervisor.control.command_plan import Forward
from rover_can_supervisor.control.driver_keeper import KeeperOptions
from rover_can_supervisor.control.supervisor import CanSupervisor, SupervisorTimes
from supervisor_readings import board, health

pytestmark = pytest.mark.unit


def watch(bus, boards):
    return BusWatch(
        bus=bus,
        interface=bus,
        driver=f"driver_{bus}",
        manager=f"manager_{bus}",
        boards=boards,
        health_topic=f"can/{bus}/health",
        get_state_service=f"driver_{bus}/get_state",
        change_state_service=f"driver_{bus}/change_state",
        control_service=f"can/{bus}/control",
    )


TIMES = SupervisorTimes(manager_timeout=3.0, state_timeout=2.0, manager_expected=True)
OPTIONS = KeeperOptions(recover=True, recover_after=2.0, max_retries=3, confirm_timeout=10.0)


def supervisor():
    return CanSupervisor(
        [watch("can0", ("fr",)), watch("can1", ("wrist",))],
        TIMES,
        OPTIONS,
        "can_supervisor",
        start=0.0,
    )


def seen(s, now, can0, can1):
    """Both drivers answer with these states, both managers report."""
    s.take_driver_state("can0", can0, now)
    s.take_driver_state("can1", can1, now)
    s.take_health("can0", health(board("fr")), now)
    s.take_health("can1", health(board("wrist")), now)


def test_the_buses_come_up_one_after_the_other():
    s = supervisor()
    seen(s, 1.0, "unconfigured", "unconfigured")
    assert s.steps(1.0) == [("can0", "configure")]
    s.step_done("can0", "configure", True, 1.1)
    seen(s, 1.2, "inactive", "unconfigured")
    assert s.steps(1.2) == [("can0", "activate")]
    s.step_done("can0", "activate", True, 1.3)
    seen(s, 1.4, "active", "unconfigured")
    assert s.steps(1.4) == [("can1", "configure")]


def test_the_second_bus_waits_while_the_first_is_not_confirmed():
    s = supervisor()
    s.take_driver_state("can0", "active", 1.0)
    s.take_driver_state("can1", "unconfigured", 1.0)
    s.take_health("can0", health(driver_alive=False), 1.0)
    assert s.steps(1.1) == []


def test_a_stop_on_purpose_through_the_supervisor_is_never_recovered():
    s = supervisor()
    seen(s, 1.0, "active", "active")
    plan = s.plan("stop", [], "can1")
    s.begin(plan)
    s.finish(plan, {"can1": True})
    seen(s, 5.0, "active", "inactive")
    assert s.steps(5.0) == []
    seen(s, 60.0, "active", "unconfigured")
    assert s.steps(60.0) == []


def test_a_command_in_flight_holds_the_keepers_of_its_buses_only():
    s = supervisor()
    seen(s, 1.0, "unconfigured", "active")
    plan = s.plan("restart", [], "can0")
    s.begin(plan)
    assert s.steps(1.0) == []
    s.finish(plan, {"can0": True})
    seen(s, 2.0, "unconfigured", "active")
    assert s.steps(2.0) == [("can0", "configure")]


def test_boards_commands_leave_the_lifecycle_alone():
    s = supervisor()
    seen(s, 1.0, "active", "active")
    plan = s.plan("stop", ["wrist"], "")
    s.begin(plan)
    s.finish(plan, {"can1": True})
    seen(s, 60.0, "active", "unconfigured")
    assert s.steps(60.0) == [("can1", "configure")]


def test_a_start_after_a_stop_brings_the_driver_up_again():
    s = supervisor()
    seen(s, 1.0, "active", "active")
    stop = s.plan("stop", [], "can1")
    s.begin(stop)
    s.finish(stop, {"can1": True})
    start = s.plan("start", [], "can1")
    s.begin(start)
    s.finish(start, {"can1": False})  # the manager failed: the supervisor tries itself
    seen(s, 5.0, "active", "inactive")
    assert s.steps(5.0) == [("can1", "activate")]


def test_the_rows_show_the_note_of_the_keeper():
    s = supervisor()
    seen(s, 1.0, "active", "inactive")
    plan = s.plan("stop", [], "can1")
    s.begin(plan)
    s.finish(plan, {"can1": True})
    seen(s, 2.0, "active", "inactive")
    overall = s.rows(2.0, bus_reports={}, board_details={}, system=None, snapshot="")[-1]
    assert overall.message == "can1: driver inactive (stopped by command)"


def test_an_invalid_plan_changes_nothing():
    s = supervisor()
    plan = s.plan("stop", ["nobody"], "")
    assert plan.error
    s.begin(plan)
    seen(s, 60.0, "active", "unconfigured")
    assert s.steps(60.0) == [("can1", "configure")]  # still wanted up: nothing was stopped


def test_forward_is_plain_data():
    assert Forward("can0", ("fr",)).boards == ("fr",)
