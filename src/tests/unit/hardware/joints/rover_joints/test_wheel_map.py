"""Which motor steers and which drives, and the duties of the eight joints."""

import math

import pytest
from builtin_interfaces.msg import Time
from rover_drive_joints.joint_names import JOINTS
from rover_joints.wheels.wheel_map import DutyCheck, WheelMap
from rover_msgs.msg import Stm32BoardState

pytestmark = pytest.mark.unit


def test_each_duty_goes_to_its_motor():
    command = WheelMap("motor1", "motor2").command(Time(), steer_duty=0.25, drive_duty=-0.5)
    assert (command.motor1.duty, command.motor2.duty) == (0.25, -0.5)
    swapped = WheelMap("motor2", "motor1").command(Time(), steer_duty=0.25, drive_duty=-0.5)
    assert (swapped.motor1.duty, swapped.motor2.duty) == (-0.5, 0.25)
    assert not command.request_check


def test_the_motors_of_a_state_are_the_steering_and_the_drive_one():
    state = Stm32BoardState()
    state.motor1.encoder.count, state.motor2.encoder.count = 5.0, 7.0
    wheels = WheelMap("motor1", "motor2")
    assert wheels.steer(state).encoder.count == 5.0 and wheels.drive(state).encoder.count == 7.0
    swapped = WheelMap("motor2", "motor1")
    assert swapped.steer(state).encoder.count == 7.0


@pytest.mark.parametrize(
    "steer, drive", [("motor1", "motor1"), ("motor3", "motor2"), ("motor1", "left")]
)
def test_a_map_that_names_no_motor_or_one_motor_twice_is_refused(steer, drive):
    with pytest.raises(ValueError):
        WheelMap(steer, drive)


def test_duties_of_all_eight_joints_in_range_pass():
    assert DutyCheck.problem(dict.fromkeys(JOINTS, 0.5)) == ""
    assert DutyCheck.problem(dict.fromkeys(JOINTS, -1.0)) == ""


@pytest.mark.parametrize("bad", [math.nan, math.inf, 1.01, -2.0, "0.5", None])
def test_one_bad_duty_refuses_all(bad):
    duty = dict.fromkeys(JOINTS, 0.5)
    duty[JOINTS[3]] = bad
    assert JOINTS[3] in DutyCheck.problem(duty)


def test_a_missing_duty_refuses_all():
    duty = dict.fromkeys(JOINTS, 0.5)
    del duty[JOINTS[0]]
    assert JOINTS[0] in DutyCheck.problem(duty)
