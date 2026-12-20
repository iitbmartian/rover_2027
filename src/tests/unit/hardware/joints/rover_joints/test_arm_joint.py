"""One joint of the arm on a fake ODrive: rest, motion, limits, the hold and every way to stop."""

import math
from dataclasses import replace

import pytest
from arm_bench import JointBench
from rover_fakes.arm.fake_odrive import CLOSED_LOOP, IDLE
from rover_joints.arm.arm_joint import JointCommand

pytestmark = pytest.mark.unit

ZERO = JointCommand(0.0)
UP = JointCommand(0.2)


def bench(zero=0.0, **changes):
    """A joint at rest that had its zero command, and its angle unless zero is None."""
    made = JointBench(**changes)
    if zero is not None:
        assert made.joint.set_zero(zero) == ""
    made.run(0.1, ZERO)
    return made


def follow(made, start, goal, seconds):
    """Positions along a line, as a trajectory gives them."""
    steps = round(seconds / 0.02)
    speed = (goal - start) / seconds
    for i in range(1, steps + 1):
        made.step(JointCommand(speed, start + (goal - start) * i / steps))


def hold_place(made, angle, seconds):
    made.run(seconds, JointCommand(0.0, angle))


def test_at_rest_the_axis_is_idle_and_nothing_more_is_said():
    made = JointBench()
    made.run(1.0)
    before = len(made.sent)
    made.run(5.0, ZERO)
    assert made.joint.mode == "rest" and made.drive.state == IDLE
    assert len(made.sent) == before


def test_a_command_held_from_before_the_start_moves_nothing_until_a_zero_came():
    made = JointBench()
    made.run(2.0, UP)
    assert made.joint.mode == "rest" and made.drive.turn_rate == 0.0
    made.run(0.1, ZERO)
    made.run(1.0, UP)
    assert made.drive.turn_rate == pytest.approx(0.2 * 100.0 / (2.0 * math.pi))


def test_a_speed_works_without_a_zero_and_a_position_does_not():
    made = bench(zero=None)
    made.run(1.0, UP)
    assert made.joint.mode == "velocity"
    made.run(4.0)
    made.run(0.5, JointCommand(0.0, 0.1))
    assert made.joint.mode == "fault"
    assert made.joint.reason == "a position needs the zero of the joint"
    made.run(0.1, ZERO)
    assert (made.joint.mode, made.joint.reason) == ("rest", "")


def test_after_the_last_motion_the_motor_holds_and_then_the_brake_does():
    made = bench()
    made.run(1.0, UP)
    made.run(2.5, ZERO)
    assert made.drive.state == CLOSED_LOOP and made.drive.turn_rate == 0.0
    made.run(1.0, ZERO)
    assert made.drive.state == IDLE and made.joint.mode == "rest"
    assert made.drive.error == 0  # the watchdog was fed to the end


def test_commands_that_stop_coming_stop_the_joint():
    made = bench()
    made.run(1.0, UP)
    made.run(0.6)
    assert made.drive.turn_rate == 0.0 and made.drive.state == CLOSED_LOOP
    made.run(3.5)
    assert made.drive.state == IDLE


def test_a_position_is_followed_and_held():
    made = bench()
    hold_place(made, 0.0, 0.6)
    assert made.joint.mode == "position"
    follow(made, 0.0, 0.3, 2.0)
    hold_place(made, 0.3, 0.5)
    assert made.joint_angle() == pytest.approx(0.3, abs=0.002)
    made.run(1.0)  # no commands: the last target holds
    assert made.joint_angle() == pytest.approx(0.3, abs=0.001) and made.drive.control == 3
    made.run(3.0)
    assert made.drive.state == IDLE


@pytest.mark.parametrize("sign", (1.0, -1.0))
def test_the_sign_turns_the_motor_and_not_the_angle(sign):
    made = bench(**{"joints.shoulder.sign": sign})
    start = made.drive.turns
    made.run(1.0, UP)
    assert math.copysign(1.0, made.drive.turns - start) == sign
    assert made.joint.angle > 0.05


def test_a_position_far_from_the_joint_is_refused_before_anything_moves():
    made = bench()
    made.run(1.0, JointCommand(0.0, 0.5))
    assert made.joint.mode == "fault" and "0.50 rad from the joint" in made.joint.reason
    assert made.drive.state == IDLE


def test_a_joint_that_does_not_follow_goes_to_its_brake():
    made = bench()
    hold_place(made, 0.0, 0.6)
    made.drive.stuck = True
    follow(made, 0.0, 0.4, 2.0)
    assert made.joint.mode == "fault" and "not following" in made.joint.reason
    assert made.drive.state == IDLE


def test_a_fault_waits_for_a_zero_and_then_moves_again():
    made = bench()
    made.run(1.0, UP)
    made.drive.fail(0x40)
    made.run(1.0, UP)
    assert made.joint.mode == "fault" and "error 0x40" in made.joint.reason
    assert made.drive.state == IDLE
    made.run(0.1, ZERO)
    made.run(1.0, UP)
    assert made.joint.mode == "velocity" and made.drive.error == 0


# -- limits ------------------------------------------------------------------------------


@pytest.mark.parametrize("way", (1.0, -1.0))
def test_the_stick_slows_down_at_a_limit_and_never_passes_it(way):
    made = bench(zero=way * 1.4)
    made.run(6.0, JointCommand(way * 0.6))
    assert abs(made.joint_angle()) <= 1.5708
    assert abs(made.joint_angle()) == pytest.approx(1.5708, abs=0.01)
    made.run(1.0, JointCommand(-way * 0.3))  # the way back is free
    assert abs(made.joint_angle()) < 1.4


def test_a_joint_past_its_limit_comes_back_and_goes_no_further():
    made = bench(zero=1.62)
    made.run(1.0, UP)
    assert made.joint_angle() == pytest.approx(1.62, abs=0.001)
    made.run(4.0)
    made.run(0.1, ZERO)
    hold_place(made, 1.62, 0.6)
    follow(made, 1.62, 1.5, 1.0)
    hold_place(made, 1.5, 0.3)
    assert made.joint_angle() == pytest.approx(1.5, abs=0.005)


def test_a_target_past_the_limit_is_cut_to_it():
    made = bench(zero=1.5)
    hold_place(made, 1.5, 0.6)
    follow(made, 1.5, 1.64, 1.0)
    assert made.joint_angle() <= 1.5708 + 0.002


def test_a_speed_above_the_largest_one_is_cut():
    made = bench(**{"joints.shoulder.max_velocity": 0.1})
    made.run(1.0, JointCommand(5.0))
    assert made.joint.zero.rate(made.drive.turn_rate) == pytest.approx(0.1)


# -- brake, silence, bad numbers ---------------------------------------------------------


@pytest.mark.parametrize("moving", (UP, JointCommand(0.0, 0.0)))
def test_the_brake_stops_the_joint_and_a_held_command_waits_for_a_zero(moving):
    made = bench()
    made.run(1.0, moving)
    made.brake = True
    before = len(made.sent)
    made.run(0.3, moving)
    assert all(c.input_velocity == 0.0 for c in made.sent[before:])
    made.run(3.5, moving)
    assert made.drive.state == IDLE
    made.brake = False
    made.run(1.0, moving)
    assert made.joint.mode == "rest" and made.drive.state == IDLE


def test_an_axis_that_is_not_heard_any_more_is_told_to_go_idle():
    made = bench()
    made.run(1.0, UP)
    made.usable = False
    made.step(UP)
    assert made.sent[-1].requested_state == 1
    assert made.joint.mode == "fault" and made.joint.reason == "the axis is not heard any more"
    made.usable = True
    made.run(1.0, UP)
    assert made.joint.mode == "fault"  # until a zero


def test_a_silent_odrive_loses_the_zero_of_its_motor_encoder():
    made = bench()
    made.silent = True
    made.run(0.8)
    made.silent = False
    made.run(0.3)
    assert not made.joint.zero.known


@pytest.mark.parametrize("command", (JointCommand(math.nan), JointCommand(0.0, math.inf)))
def test_a_command_that_is_no_number_moves_nothing(command):
    made = bench()
    made.run(1.0, command)
    assert made.drive.state == IDLE and made.joint.reason == "the command is not a number"


def test_a_zero_is_set_at_rest_only():
    made = bench()
    made.run(1.0, UP)
    assert made.joint.set_zero(0.0) == "the joint is not at rest"


def test_a_joint_past_its_limit_cannot_creep_outward_with_its_targets():
    made = bench(zero=1.62)
    hold_place(made, 1.62, 0.6)
    follow(made, 1.62, 1.60, 0.5)
    follow(made, 1.60, 1.69, 1.0)
    assert made.joint_angle() <= 1.607  # where it was when the targets turned around


def test_limits_that_change_live_hold_at_once():
    made = bench()
    hold_place(made, 0.0, 0.6)
    follow(made, 0.0, 0.2, 1.0)
    made.joint.rules = replace(made.joint.rules, upper=0.25)
    follow(made, 0.2, 0.32, 1.0)
    assert made.joint_angle() <= 0.252
