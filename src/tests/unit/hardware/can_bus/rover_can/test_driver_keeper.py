"""DriverKeeper: the next lifecycle step of one driver. It brings a driver up, brings a fallen
one back after a pause, and never undoes a stop that somebody chose."""

import pytest
from rover_can_supervisor.control.driver_keeper import DriverKeeper, KeeperOptions

pytestmark = pytest.mark.unit

OPTIONS = KeeperOptions(recover=True, recover_after=2.0, max_retries=3, confirm_timeout=10.0)


def keeper(**given):
    values = {"recover": True, "recover_after": 2.0, "max_retries": 3, "confirm_timeout": 10.0}
    return DriverKeeper(KeeperOptions(**{**values, **given}))


def decide(k, now, state, confirmed=True, may_start=True, state_time=None):
    return k.decide(now, state, now if state_time is None else state_time, confirmed, may_start)


def bring_up(k, now=0.0):
    """Start through configure and activate; returns the time after."""
    assert decide(k, now, "unconfigured") == "configure"
    k.done("configure", True, now)
    assert decide(k, now + 0.5, "inactive") == "activate"
    k.done("activate", True, now + 0.5)
    assert decide(k, now + 1.0, "active") is None
    return now + 1.0


def test_it_configures_then_activates_at_once():
    k = keeper()
    bring_up(k)
    assert k.phase == "up"


def test_an_unconfigured_driver_waits_for_the_earlier_buses():
    k = keeper()
    assert decide(k, 0.0, "unconfigured", may_start=False) is None
    assert decide(k, 1.0, "unconfigured", may_start=True) == "configure"


def test_the_bus_is_settled_when_the_manager_sees_the_driver():
    k = keeper()
    assert decide(k, 0.0, "active", confirmed=False) is None
    assert k.phase == "starting"
    assert decide(k, 1.0, "active", confirmed=True) is None
    assert k.phase == "up"


def test_a_manager_that_never_confirms_does_not_hold_the_next_bus_for_ever():
    k = keeper()
    decide(k, 0.0, "active", confirmed=False)
    decide(k, 9.0, "active", confirmed=False)
    assert k.phase == "starting"
    decide(k, 10.5, "active", confirmed=False)
    assert k.phase == "up"


def test_no_second_step_while_one_is_running():
    k = keeper()
    assert decide(k, 0.0, "unconfigured") == "configure"
    assert decide(k, 0.1, "unconfigured") is None


def test_a_reading_older_than_the_last_step_is_not_trusted():
    k = keeper()
    decide(k, 0.0, "unconfigured")
    k.done("configure", True, 1.0)
    assert decide(k, 1.1, "unconfigured", state_time=0.9) is None
    assert decide(k, 1.2, "inactive", state_time=1.1) == "activate"


def test_a_driver_that_fell_to_unconfigured_comes_back_after_the_pause():
    k = keeper()
    t = bring_up(k)
    assert decide(k, t + 1.0, "unconfigured") is None
    assert decide(k, t + 2.9, "unconfigured") is None
    assert decide(k, t + 3.1, "unconfigured") == "configure"


def test_after_a_configure_it_goes_on_with_the_activate_at_once():
    k = keeper()
    t = bring_up(k)
    decide(k, t + 1.0, "unconfigured")
    assert decide(k, t + 3.1, "unconfigured") == "configure"
    k.done("configure", True, t + 3.2)
    assert decide(k, t + 3.3, "inactive") == "activate"


def test_a_driver_that_somebody_deactivated_stays_down():
    k = keeper()
    t = bring_up(k)
    assert decide(k, t + 1.0, "inactive") is None
    assert decide(k, t + 60.0, "inactive") is None


def test_recovery_off_leaves_a_fallen_driver_alone():
    k = keeper(recover=False)
    t = bring_up(k)
    assert decide(k, t + 60.0, "unconfigured") is None


def test_a_stop_on_purpose_is_never_undone():
    k = keeper()
    t = bring_up(k)
    k.stop_on_purpose()
    assert k.phase == "stopped"
    assert k.note == "stopped by command"
    assert decide(k, t + 60.0, "unconfigured") is None
    assert decide(k, t + 61.0, "inactive") is None


def test_a_start_command_wakes_a_stopped_driver_up_again():
    k = keeper()
    t = bring_up(k)
    k.stop_on_purpose()
    k.start_wanted()
    assert k.phase == "starting"
    assert decide(k, t + 1.0, "inactive") == "activate"


def test_a_command_in_flight_holds_the_keeper():
    k = keeper()
    k.hold(True)
    assert decide(k, 0.0, "unconfigured") is None
    k.hold(False)
    assert decide(k, 0.1, "unconfigured") == "configure"


def test_a_failed_step_is_tried_again_after_the_pause_and_given_up_after_the_limit():
    k = keeper()
    now = 0.0
    for tries in range(1, 4):
        assert decide(k, now, "unconfigured") == "configure"
        k.done("configure", False, now)
        assert decide(k, now + 1.0, "unconfigured") is None  # inside the pause
        now += 2.5
        if tries < 3:
            assert k.phase == "starting"
    assert k.phase == "gave up"
    assert k.note == "gave up after 3 tries"
    assert decide(k, now + 100.0, "unconfigured") is None


def test_a_driver_that_got_active_resets_the_tries():
    k = keeper()
    decide(k, 0.0, "unconfigured")
    k.done("configure", False, 0.0)
    assert decide(k, 2.5, "unconfigured") == "configure"
    k.done("configure", True, 2.5)
    decide(k, 3.0, "inactive")
    k.done("activate", True, 3.0)
    decide(k, 4.0, "active")
    assert k.note == ""


def test_a_driver_with_no_answer_or_finalized_gets_no_step():
    k = keeper()
    assert decide(k, 0.0, "no answer") is None
    assert decide(k, 0.0, "finalized") is None
    assert decide(k, 0.0, "waiting") is None


def test_the_note_says_what_it_is_doing():
    k = keeper()
    assert k.note == "bringing up"
    t = bring_up(k)
    assert k.note == ""
    decide(k, t + 3.0, "unconfigured")
    decide(k, t + 6.0, "unconfigured")
    k.done("configure", False, t + 6.0)
    assert k.note == "recovering, try 2 of 3"


def test_a_driver_found_inactive_at_the_start_is_left_alone():
    """A supervisor that restarts meets a driver somebody stopped: it stays stopped."""
    k = keeper()
    assert decide(k, 0.0, "inactive") is None
    assert k.phase == "stopped"
    assert k.note == "left inactive"
    assert decide(k, 60.0, "inactive") is None
    assert k.phase == "stopped"  # the buses after it are not held up


def test_a_stopped_driver_that_was_left_alone_starts_on_command():
    k = keeper()
    decide(k, 0.0, "inactive")
    k.start_wanted()
    assert decide(k, 1.0, "inactive") == "activate"
