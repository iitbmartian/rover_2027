"""The gripper's servo position: none until the operator has moved the servo, never the start value
alone."""

import math

import pytest
from rover_arm_control.joint.servo_position import ServoPosition

pytestmark = pytest.mark.unit


def test_no_position_exists_before_the_operator_moves_the_servo():
    servo = ServoPosition()
    assert not servo.is_set
    assert math.isnan(servo.step(0.0, 0.1, motor_moves=False))
    assert math.isnan(servo.step(0.0, 0.1, motor_moves=True))  # the motor moves, still none
    assert not servo.is_set


def test_the_first_move_counts_from_the_middle_and_is_not_the_middle_itself():
    servo = ServoPosition()
    assert servo.step(0.5, 0.1, motor_moves=False) == pytest.approx(0.55)
    assert servo.is_set


def test_once_set_the_position_is_held_while_the_motor_moves_and_left_alone_otherwise():
    servo = ServoPosition()
    servo.step(1.0, 0.1, motor_moves=False)
    assert servo.step(0.0, 0.1, motor_moves=True) == pytest.approx(0.6)
    assert math.isnan(servo.step(0.0, 0.1, motor_moves=False))
    assert servo.step(0.0, 0.1, motor_moves=True) == pytest.approx(0.6)  # kept through a stop


@pytest.mark.parametrize("speed,end", [(10.0, 1.0), (-10.0, 0.0)])
def test_the_position_stays_inside_the_range(speed, end):
    assert ServoPosition().step(speed, 1.0, motor_moves=False) == end
