"""What an arm board may be sent: the brake, the wait for a zero after a stop and the command age.
The cases of the stage 1 command guard, now run on CommandLock."""

import pytest
from rover_arm_control.boards.command_lock import CommandLock, Verdict

pytestmark = pytest.mark.unit


def lock(require_zero_after_stop=True, max_command_age=0.5):
    return CommandLock(require_zero_after_stop, max_command_age)


def opened():
    """A lock past its start: the first zero came."""
    found = lock()
    found.check(zero=True, age=None)
    return found


def test_commands_pass_after_the_first_zero_without_a_brake():
    found = lock()
    assert found.check(zero=True, age=None) is Verdict.SEND
    assert found.check(zero=False, age=None) is Verdict.SEND
    assert found.check(zero=True, age=None) is Verdict.SEND


def test_a_brake_turns_every_command_into_a_stop_until_it_is_released():
    found = opened()
    found.brake(True)
    assert found.stopped
    assert found.check(zero=False, age=None) is Verdict.STOP
    assert found.check(zero=True, age=None) is Verdict.STOP
    found.brake(False)
    assert not found.stopped
    assert found.check(zero=True, age=None) is Verdict.SEND  # a zero is the first after it
    assert found.check(zero=False, age=None) is Verdict.SEND


def test_no_brake_message_at_all_never_stops():
    found = lock()
    assert not found.stopped  # only a person engages the brake, silence does not
    assert found.check(zero=True, age=None) is Verdict.SEND
    assert found.check(zero=False, age=None) is Verdict.SEND
    assert not found.stopped


def test_after_the_start_motion_needs_a_zero_command():
    found = lock()
    assert found.check(zero=False, age=None) is Verdict.WAIT_ZERO  # held down while this started
    assert found.check(zero=False, age=None) is Verdict.WAIT_ZERO
    assert found.check(zero=True, age=None) is Verdict.SEND  # a zero is always obeyed
    assert found.check(zero=False, age=None) is Verdict.SEND


def test_after_a_brake_motion_needs_a_zero_command_and_a_held_command_stays_stopped():
    found = opened()
    assert found.check(zero=False, age=None) is Verdict.SEND
    found.brake(True)
    assert [found.check(zero=False, age=None) for _ in range(3)] == [Verdict.STOP] * 3
    found.brake(False)
    assert found.check(zero=False, age=None) is Verdict.WAIT_ZERO  # still held down
    assert found.check(zero=False, age=None) is Verdict.WAIT_ZERO
    assert found.check(zero=True, age=None) is Verdict.SEND
    assert found.check(zero=False, age=None) is Verdict.SEND


def test_a_brake_without_commands_still_waits_for_a_zero_after_it():
    found = opened()
    found.brake(True)
    found.brake(False)
    assert found.check(zero=False, age=None) is Verdict.WAIT_ZERO


def test_a_lost_board_needs_a_zero_too():
    found = opened()
    found.need_zero()
    assert found.check(zero=False, age=None) is Verdict.WAIT_ZERO
    assert found.check(zero=True, age=None) is Verdict.SEND


def test_require_zero_after_stop_false_sends_at_once():
    found = lock(require_zero_after_stop=False)
    assert found.check(zero=False, age=None) is Verdict.SEND
    found.brake(True)
    found.brake(False)
    assert found.check(zero=False, age=None) is Verdict.SEND
    found.need_zero()
    assert found.check(zero=False, age=None) is Verdict.SEND


def test_a_command_older_than_max_command_age_is_refused_but_a_stop_is_not():
    found = opened()
    assert found.check(zero=False, age=0.4) is Verdict.SEND
    assert found.check(zero=False, age=0.6) is Verdict.STALE
    assert found.check(zero=False, age=None) is Verdict.SEND  # no stamp: accepted
    assert found.check(zero=False, age=-3.0) is Verdict.SEND  # a stamp ahead of the clock too
    assert found.check(zero=True, age=99.0) is Verdict.SEND  # stop commands are always obeyed


def test_an_old_command_does_not_end_the_wait_for_a_zero():
    found = lock()
    assert found.check(zero=False, age=5.0) is Verdict.STALE  # a replay after a long stall
    assert found.check(zero=False, age=0.0) is Verdict.WAIT_ZERO  # the first fresh one still waits


def test_max_command_age_zero_is_off():
    found = lock(max_command_age=0.0)
    found.check(zero=True, age=None)
    assert found.check(zero=False, age=100.0) is Verdict.SEND


def test_new_values_apply_to_the_next_command_and_turning_the_wait_off_ends_it():
    found = lock()
    assert found.check(zero=False, age=None) is Verdict.WAIT_ZERO
    found.configure(require_zero_after_stop=False, max_command_age=0.1)
    assert found.check(zero=False, age=0.05) is Verdict.SEND
    assert found.check(zero=False, age=0.2) is Verdict.STALE
