"""The box switch: old box off, connect, first new frame, then the new box is active."""

import pytest
from rover_bio_control.box_supervisor.box_switch import BoxSwitch, SwitchAction, SwitchTimeouts

pytestmark = pytest.mark.unit

TIMEOUTS = SwitchTimeouts(confirm=1.0, connect=3.0, first_frame=2.0)


def connected(box=2):
    """A switch with box active, reached at time 0 to 1."""
    made = BoxSwitch(TIMEOUTS)
    made.start(box, 0.0)
    assert made.tick(0.0) == SwitchAction.CONNECT
    made.on_connect_reply(True, "connected", 0.5)
    made.on_frame(0.6, 0.6)
    assert made.tick(0.7) == SwitchAction.DONE
    return made


def test_with_no_old_box_it_connects_at_once_and_becomes_active_on_a_new_frame():
    made = BoxSwitch(TIMEOUTS)
    made.start(2, 0.0)
    assert made.stage == "connecting"
    assert made.tick(0.0) == SwitchAction.CONNECT
    assert made.tick(0.1) == SwitchAction.WAIT
    made.on_connect_reply(True, "connected", 0.5)
    assert made.stage == "waiting_frame"
    made.on_frame(0.6, 0.6)
    assert made.tick(0.7) == SwitchAction.DONE
    assert (made.stage, made.active_box) == ("active", 2)
    assert made.result.success


def test_the_old_box_is_switched_off_and_confirmed_before_the_connect():
    made = connected(box=1)
    made.start(3, 10.0)
    assert made.active_box == 0
    assert made.stage == "switching_off"
    assert made.tick(10.0) == SwitchAction.SWITCH_OFF
    assert made.tick(10.1) == SwitchAction.WAIT
    made.on_state(1, False, False, 10.2)
    assert made.tick(10.3) == SwitchAction.CONNECT
    made.on_connect_reply(True, "connected", 10.4)
    made.on_frame(10.5, 10.5)
    assert made.tick(10.6) == SwitchAction.DONE
    assert made.result.success and "not confirmed" not in made.result.message


def test_an_unconfirmed_old_box_off_still_switches_and_the_result_says_so():
    made = connected(box=1)
    made.start(3, 10.0)
    made.tick(10.0)
    made.on_state(1, False, True, 10.2)
    assert made.tick(10.9) == SwitchAction.WAIT
    assert made.tick(11.0) == SwitchAction.CONNECT
    made.on_connect_reply(True, "connected", 11.1)
    made.on_frame(11.2, 11.2)
    made.tick(11.3)
    assert made.result.success
    assert "old box off not confirmed" in made.result.message


def test_a_refused_connect_fails_with_the_driver_message():
    made = BoxSwitch(TIMEOUTS)
    made.start(2, 0.0)
    made.tick(0.0)
    made.on_connect_reply(False, "no route to host", 0.5)
    assert made.tick(0.6) == SwitchAction.DONE
    assert (made.stage, made.active_box) == ("failed", 0)
    assert not made.result.success and "no route to host" in made.result.message


def test_a_connect_without_a_reply_times_out():
    made = BoxSwitch(TIMEOUTS)
    made.start(2, 0.0)
    made.tick(0.0)
    assert made.tick(2.9) == SwitchAction.WAIT
    assert made.tick(3.0) == SwitchAction.DONE
    assert "connect_box did not answer" in made.result.message


def test_no_first_frame_fails():
    made = BoxSwitch(TIMEOUTS)
    made.start(2, 0.0)
    made.tick(0.0)
    made.on_connect_reply(True, "connected", 0.5)
    assert made.tick(2.4) == SwitchAction.WAIT
    assert made.tick(2.5) == SwitchAction.DONE
    assert made.stage == "failed" and "no frame from box 2" in made.result.message


def test_a_frame_that_arrived_before_the_connect_call_does_not_count():
    made = BoxSwitch(TIMEOUTS)
    made.start(2, 0.0)
    made.tick(1.0)
    made.on_connect_reply(True, "connected", 1.2)
    made.on_frame(0.9, 1.3)
    assert made.tick(1.4) == SwitchAction.WAIT
    assert made.stage == "waiting_frame"


def test_the_same_box_again_reconnects_without_switching_off():
    made = connected(box=2)
    made.start(2, 5.0)
    assert (made.stage, made.active_box, made.reconnect) == ("connecting", 0, True)
    assert made.tick(5.0) == SwitchAction.CONNECT
    made.on_connect_reply(True, "connected", 5.1)
    made.on_frame(5.2, 5.2)
    assert made.tick(5.3) == SwitchAction.DONE
    assert (made.stage, made.active_box) == ("active", 2)
    assert made.result.success and made.result.message == "box 2 reconnected"


def test_another_box_is_not_a_reconnect():
    made = connected(box=2)
    made.start(3, 5.0)
    assert not made.reconnect


def test_done_is_given_once():
    made = connected(box=2)
    assert made.tick(1.0) == SwitchAction.WAIT
    assert not made.busy
