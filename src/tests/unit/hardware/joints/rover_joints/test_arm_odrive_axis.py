"""One ODrive axis and the zero of its joint: turns to radians, the order of a start, the faults."""

import math

import pytest
from arm_bench import arm_values
from rover_joints.arm.arm_parameters import ArmSettings
from rover_joints.arm.joint_zero import JointZero
from rover_joints.arm.odrive.axis_gains import GainSender
from rover_joints.arm.odrive.odrive_axis import AxisReport, Control, OdriveAxis, Phase, Setpoint

pytestmark = pytest.mark.unit

SETTINGS = ArmSettings(arm_values().__getitem__)
SPEED = Setpoint(Control.VELOCITY, 0.5)
PLACE = Setpoint(Control.POSITION, 0.1, 7.0)


def axis(state=1, error=0, result=0, position=7.0):
    made = OdriveAxis(SETTINGS.numbers(), GainSender(SETTINGS.gains("shoulder")))
    made.heard(AxisReport(error, state, result, position))
    return made


def running(setpoint, result=0):
    """An axis that went through its start, and the time."""
    made, now = axis(), 10.0
    for _ in range(3):
        made.step(setpoint, now)
        now += 0.11
    made.heard(AxisReport(0, 8, result, 7.0))
    made.step(setpoint, now)
    return made, now


# -- the zero ---------------------------------------------------------------------------


@pytest.mark.parametrize("sign", (1.0, -1.0))
def test_turns_and_radians_convert_both_ways(sign):
    zero = JointZero(50.0, sign)
    zero.set(turns=12.0, angle=-1.7657)
    assert zero.angle(12.0) == pytest.approx(-1.7657)
    assert zero.angle(12.0 + sign * 25.0) == pytest.approx(-1.7657 + math.pi)
    assert zero.turns(zero.angle(3.3)) == pytest.approx(3.3)
    assert zero.rate(zero.turn_rate(0.4)) == pytest.approx(0.4)
    assert math.copysign(1.0, zero.turn_rate(0.4)) == sign


def test_without_a_zero_there_is_a_speed_but_no_angle():
    zero = JointZero(100.0, 1.0)
    assert math.isnan(zero.angle(5.0)) and math.isnan(zero.turns(0.1))
    assert zero.rate(100.0) == pytest.approx(2.0 * math.pi)


def test_a_restart_takes_the_zero_of_a_motor_encoder_and_not_of_one_that_keeps_its_place():
    motor, joint = JointZero(100.0, 1.0), JointZero(1.0, 1.0, kept_turns=0.25)
    motor.set(3.0, 0.0)
    assert (motor.lost(), motor.known, motor.lost()) == (True, False, False)
    assert (joint.lost(), joint.known) == (False, True)
    assert joint.angle(0.5) == pytest.approx(math.pi / 2)  # joint turns, no gear between


def test_a_nan_estimate_gives_no_angle():
    zero = JointZero(100.0, 1.0)
    zero.set(0.0, 0.0)
    assert math.isnan(zero.angle(math.nan))


# -- the start --------------------------------------------------------------------------


@pytest.mark.parametrize("setpoint", (SPEED, PLACE))
def test_a_start_goes_in_steps_and_keeps_the_axis_where_it_is(setpoint):
    made = axis()
    first = made.step(setpoint, 10.0)
    assert (first.requested_state, first.clear_errors, first.control_mode) == (1, True, -1)
    assert first.gains == SETTINGS.gains("shoulder")
    assert made.step(setpoint, 10.05) is None  # not before start_step
    second = made.step(setpoint, 10.11)
    modes = (3, 3) if setpoint is PLACE else (2, 1)
    assert (second.requested_state, second.control_mode, second.input_mode) == (-1, *modes)
    third = made.step(setpoint, 10.22)
    assert (third.requested_state, third.control_mode) == (8, -1)
    for command in (first, second, third):
        if setpoint is PLACE:
            assert command.input_position == 7.0 and math.isnan(command.input_velocity)
        else:
            assert command.input_velocity == 0.0 and math.isnan(command.input_position)
    assert made.running is None


@pytest.mark.parametrize("result", (0, 1))  # SUCCESS, and BUSY as firmware 0.6.11 says
def test_an_axis_in_closed_loop_without_an_error_runs_whatever_the_result(result):
    made, now = running(SPEED, result)
    assert made.running is Control.VELOCITY
    assert made.step(SPEED, now).input_velocity == 0.5


def test_closed_loop_is_asked_for_again_and_a_start_that_takes_too_long_is_a_fault():
    made, now, asked = axis(), 10.0, 0
    while made.phase is not Phase.REST or now == 10.0:
        command = made.step(SPEED, now)
        asked += command is not None and command.requested_state == 8
        now += 0.02
        assert now < 20.0
    assert asked >= 7
    assert made.fault.startswith("did not enter closed loop: state 1")
    assert command.requested_state == 1


def test_an_old_error_is_cleared_and_does_not_count_before_closed_loop():
    made = axis(error=0x1000000)
    assert made.step(SPEED, 10.0).clear_errors
    made.step(SPEED, 10.11)
    made.step(SPEED, 10.22)
    made.heard(AxisReport(0, 8, 0, 7.0))
    assert made.step(SPEED, 10.4).input_velocity == 0.5


@pytest.mark.parametrize("state, error", ((1, 0), (8, 0x40), (1, 0x1000000)))
def test_an_axis_that_leaves_closed_loop_or_reports_an_error_goes_to_rest(state, error):
    made, now = running(SPEED)
    made.heard(AxisReport(error, state, 0, 7.0))
    assert made.step(SPEED, now + 0.02).requested_state == 1
    assert made.phase is Phase.REST and "left closed loop" in made.fault


def test_idle_goes_out_at_once_and_again_until_it_is_confirmed():
    made, now = running(SPEED)
    assert made.step(None, now + 0.02).requested_state == 1
    assert made.step(None, now + 0.04) is None
    assert made.step(None, now + 0.60).requested_state == 1  # still says closed loop
    made.heard(AxisReport(0, 1, 0, 7.0))
    made.step(None, now + 0.62)
    assert made.step(None, now + 5.0) is None


# -- the change of the control while it runs --------------------------------------------


def test_the_new_set_point_goes_out_before_the_new_mode_both_ways():
    made, now = running(SPEED)
    still = Setpoint(Control.VELOCITY, 0.0)
    made.step(still, now)
    for target, modes in ((PLACE, (3, 3)), (still, (2, 1)), (PLACE, (3, 3))):
        sent = []
        while made.running is not target.control:
            now += 0.02
            sent.append(made.step(target, now))
        assert [c.control_mode for c in sent[:-1]] == [-1] * (len(sent) - 1) and len(sent) >= 5
        assert (sent[-1].control_mode, sent[-1].input_mode) == modes


def test_a_change_that_is_taken_back_starts_again_the_next_time():
    made, now = running(SPEED)
    made.step(PLACE, now + 0.02)
    made.step(SPEED, now + 0.04)
    assert made.step(PLACE, now + 5.0).control_mode == -1
