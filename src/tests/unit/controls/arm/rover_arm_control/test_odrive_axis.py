"""One ODrive axis: the start sequence, readiness from its status, and the command of its part of an
arm command. The cases of the stage 1 ODrive node; a frame there is the fields of
an OdriveBoardCommand here, in motor turns."""

import math

import pytest
from rover_arm_control.boards.odrive_axis import (
    AxisConfig,
    AxisStatus,
    AxisTarget,
    Change,
    OdriveAxis,
    Refusal,
)

pytestmark = pytest.mark.unit

PI = math.pi


def config(gear_ratio=100.0, **values):
    """The values of configs/arm/boards.yaml for the shoulder; the config has no default."""
    found = {
        "gear_ratio": gear_ratio,
        "zero_offset_turns": 0.0,
        "direction": 1.0,
        "max_velocity": 0.0,
        "min_position": 0.0,
        "max_position": 0.0,
        "closed_loop_state": 8,
        "position_mode": 3,
        "velocity_mode": 2,
        "passthrough_input": 1,
        "status_timeout": 0.5,
        "mode_resend_period": 1.0,
        "max_feedforward": 32.767,
    }
    return AxisConfig(**{**found, **values})


def say(axis, state, now):
    """A status as arm_boards makes it: ready in closed loop (8), else not."""
    return axis.status(AxisStatus(0, state, 0), state == 8, now)


def velocity(value):
    return AxisTarget(position_control=False, velocity=value)


def test_the_start_sequence_asks_for_closed_loop_and_position_mode():
    command = OdriveAxis(config()).start()
    assert (command.requested_state, command.control_mode, command.input_mode) == (8, 3, 1)
    assert math.isnan(command.input_position) and math.isnan(command.input_velocity)


def test_the_start_sequence_repeats_until_the_status_confirms():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)  # before the first send: not a confirmation of it
    assert axis.start() is not None
    say(axis, 1, 0.1)
    assert axis.start() is not None
    say(axis, 8, 0.2)
    assert axis.start() is None


def test_ready_needs_a_status_that_says_so_and_is_recent():
    axis = OdriveAxis(config())
    assert not axis.ready(0.0)
    assert say(axis, 8, 0.0) is Change.BECAME_READY
    assert axis.ready(0.5)
    assert not axis.ready(0.51)  # the reading side went quiet
    assert axis.check(0.51) is Change.LOST_READY
    assert axis.check(0.6) is Change.NONE
    assert say(axis, 1, 1.0) is Change.NONE
    assert not axis.ready(1.0)
    # ready is what the status says, whatever its numbers
    assert axis.status(AxisStatus(0, 8, 0), False, 1.1) is Change.NONE
    assert not axis.ready(1.1)
    say(axis, 8, 1.2)
    assert axis.status(AxisStatus(0, 8, 0), False, 1.3) is Change.LOST_READY
    assert not axis.ready(1.3)
    assert axis.status(AxisStatus(1, 1, 0), False, 1.4) is Change.NONE
    assert axis.last_status.error == 1


def test_an_old_status_counts_from_its_stamp_not_its_arrival():
    axis = OdriveAxis(config())
    axis.status(AxisStatus(0, 8, 0), True, 10.0, age=0.6)  # waited longer than status_timeout
    assert not axis.ready(10.0)
    axis.status(AxisStatus(0, 8, 0), True, 10.0, age=0.4)
    assert axis.ready(10.05)
    assert not axis.ready(10.15)  # 0.4 s of its 0.5 s were gone
    axis.status(AxisStatus(0, 8, 0), True, 20.0, age=-3.0)  # a stamp from the future gains nothing
    assert axis.ready(20.5)
    assert not axis.ready(20.51)


def test_no_command_until_the_axis_is_ready():
    axis = OdriveAxis(config())
    assert axis.command(velocity(1.0), 0.0) == (Refusal.NOT_READY, None)
    say(axis, 8, 0.0)
    assert axis.command(velocity(1.0), 0.0)[0] is Refusal.NONE
    assert axis.command(velocity(1.0), 1.0)[0] is Refusal.NOT_READY  # stale


def test_the_other_axis_not_ready_does_not_stop_this_one():
    shoulder, elbow = OdriveAxis(config(100.0)), OdriveAxis(config(50.0))
    say(shoulder, 8, 0.0)
    say(elbow, 1, 0.0)  # idle, not ready
    assert shoulder.command(velocity(1.0), 0.0)[0] is Refusal.NONE
    assert elbow.command(velocity(1.0), 0.0) == (Refusal.NOT_READY, None)


def test_position_uses_gear_offset_direction_and_feed_forward():
    shoulder = OdriveAxis(config(100.0, zero_offset_turns=2.0))
    elbow = OdriveAxis(config(50.0, zero_offset_turns=-1.0, direction=-1.0))
    say(shoulder, 8, 0.0)
    say(elbow, 8, 0.0)
    refusal, command = shoulder.command(AxisTarget(True, PI, 2 * PI * 0.001), 0.0)
    assert refusal is Refusal.NONE
    assert (command.control_mode, command.input_mode) == (3, 1)  # the mode first: not known
    assert command.input_position == pytest.approx(52.0)  # 0.5 turn * 100 + 2
    assert command.velocity_feedforward == pytest.approx(0.1)  # turn/s
    assert math.isnan(command.input_velocity)
    _, command = elbow.command(AxisTarget(True, PI / 2, 2 * PI * 0.01), 0.0)
    assert command.input_position == pytest.approx(-13.5)  # -(0.25 turn * 50) - 1
    assert command.velocity_feedforward == pytest.approx(-0.5)


def test_a_feed_forward_beyond_the_int16_limit_is_clamped_not_refused():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    refusal, fast = axis.command(AxisTarget(True, 0.0, 2 * PI), 0.0)  # 100 turn/s of the motor
    assert refusal is Refusal.NONE and fast.velocity_feedforward == pytest.approx(32.767)
    _, back = axis.command(AxisTarget(True, 0.0, -2 * PI), 0.0)
    assert back.velocity_feedforward == pytest.approx(-32.767)
    _, within = axis.command(AxisTarget(True, 0.0, 2 * PI * 0.3), 0.0)  # 30 turn/s
    assert within.velocity_feedforward == pytest.approx(30.0)


def test_a_velocity_is_turns_per_second_of_the_motor():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    _, command = axis.command(velocity(2 * PI), 0.0)
    assert (command.control_mode, command.input_mode) == (2, 1)
    assert command.input_velocity == pytest.approx(100.0)
    assert math.isnan(command.input_position) and math.isnan(command.velocity_feedforward)
    elbow = OdriveAxis(config(50.0))
    say(elbow, 8, 0.0)
    _, command = elbow.command(velocity(0.03), 0.0)
    assert command.input_velocity == pytest.approx(0.2387324, rel=1e-6)


def test_the_control_mode_is_sent_only_when_it_changes():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    _, first = axis.command(velocity(0.0), 0.0)
    assert (first.control_mode, first.input_mode) == (2, 1)
    _, again = axis.command(velocity(0.0), 0.0)
    assert (again.control_mode, again.input_mode) == (-1, -1)
    _, position = axis.command(AxisTarget(True, 0.0, 0.0), 0.0)
    assert (position.control_mode, position.input_mode) == (3, 1)


def test_the_control_mode_is_sent_again_after_a_reboot_or_a_gap():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    axis.command(velocity(0.0), 0.0)
    say(axis, 1, 0.1)  # rebooted, idle
    say(axis, 8, 0.2)
    assert axis.command(velocity(0.0), 0.2)[1].control_mode == 2
    assert axis.command(velocity(0.0), 0.2)[1].control_mode == -1
    say(axis, 8, 2.0)  # a silent time nothing else noticed
    assert axis.command(velocity(0.0), 2.0)[1].control_mode == 2


def test_the_control_mode_is_sent_again_after_the_period_while_commands_flow():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    axis.command(velocity(0.0), 0.0)
    say(axis, 8, 0.5)
    assert axis.command(velocity(0.0), 0.5)[1].control_mode == -1
    say(axis, 8, 1.0)
    assert axis.command(velocity(0.0), 1.0)[1].control_mode == 2
    assert axis.command(velocity(0.0), 1.5)[1].control_mode == -1


def test_a_period_of_zero_sends_the_mode_only_on_a_change():
    axis = OdriveAxis(config(mode_resend_period=0.0))
    say(axis, 8, 0.0)
    assert axis.command(velocity(0.0), 0.0)[1].control_mode == 2
    for step in range(1, 11):  # four seconds of one ready run
        now = step * 0.4
        say(axis, 8, now)
        assert axis.command(velocity(0.0), now)[1].control_mode == -1


@pytest.mark.parametrize(
    "bad",
    [
        AxisTarget(True, math.nan, 0.0),
        AxisTarget(True, 0.0, math.nan),
        AxisTarget(True, 1e39, 0.0),
        velocity(math.inf),
    ],
)
def test_a_value_that_is_not_finite_or_does_not_fit_sends_nothing(bad):
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    assert axis.command(bad, 0.0) == (Refusal.BAD_VALUE, None)
    # the position is not used in velocity control, and a refused command did not say the mode
    refusal, command = axis.command(AxisTarget(False, math.nan, 0.0), 0.0)
    assert refusal is Refusal.NONE and command.control_mode == 2


def test_an_axis_that_leaves_closed_loop_is_started_again():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    axis.start()
    say(axis, 8, 0.1)  # confirmed
    assert axis.start() is None
    say(axis, 1, 0.2)  # reset, idle
    assert axis.start() is not None
    say(axis, 8, 0.3)
    assert axis.start() is None
    # a silent loss seen only by the retry timer
    assert axis.check(5.0) is Change.LOST_READY
    assert axis.start() is not None


def test_no_limits_are_set_by_default_so_any_speed_is_sent():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    assert axis.command(velocity(1e6), 0.0)[0] is Refusal.NONE
    assert axis.command(AxisTarget(True, -1e3, 0.0), 0.0)[0] is Refusal.NONE


def test_a_velocity_above_max_velocity_is_refused():
    axis = OdriveAxis(config(max_velocity=1.0))
    say(axis, 8, 0.0)
    assert axis.command(velocity(1.0), 0.0)[0] is Refusal.NONE
    assert axis.command(velocity(-1.0), 0.0)[0] is Refusal.NONE
    assert axis.command(velocity(1.01), 0.0) == (Refusal.OUT_OF_LIMIT, None)
    # in position control the velocity is the feed forward: the same limit
    assert axis.command(AxisTarget(True, 0.0, 2.0), 0.0)[0] is Refusal.OUT_OF_LIMIT


def test_an_axis_out_of_its_limit_refuses_itself_only_not_the_other():
    shoulder = OdriveAxis(config(min_position=-1.0, max_position=2.0))
    elbow = OdriveAxis(config(50.0))  # no limit: max is not above min
    say(shoulder, 8, 0.0)
    say(elbow, 8, 0.0)
    assert shoulder.command(AxisTarget(True, -1.0, 0.0), 0.0)[0] is Refusal.NONE
    assert shoulder.command(AxisTarget(True, 2.0, 0.0), 0.0)[0] is Refusal.NONE
    assert shoulder.command(AxisTarget(True, 2.01, 0.0), 0.0)[0] is Refusal.OUT_OF_LIMIT
    assert shoulder.command(AxisTarget(True, -1.01, 0.0), 0.0)[0] is Refusal.OUT_OF_LIMIT
    assert elbow.command(AxisTarget(True, 50.0, 0.0), 0.0)[0] is Refusal.NONE
    # the position is not used in velocity control
    assert shoulder.command(AxisTarget(False, 9.0, 0.0), 0.0)[0] is Refusal.NONE


def test_new_limits_apply_to_the_next_command():
    axis = OdriveAxis(config())
    say(axis, 8, 0.0)
    assert axis.command(velocity(2.0), 0.0)[0] is Refusal.NONE
    axis.configure(max_velocity=1.0)
    assert axis.command(velocity(2.0), 0.0)[0] is Refusal.OUT_OF_LIMIT


@pytest.mark.parametrize(
    "values",
    [
        {"gear_ratio": 0.0},
        {"max_velocity": -1.0},
        {"min_position": 1.0, "max_position": 0.0},
        {"max_feedforward": 0.0},
    ],
)
def test_values_that_cannot_be_used_are_refused(values):
    with pytest.raises(ValueError):
        config(**values)
