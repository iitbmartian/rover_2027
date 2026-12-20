"""The arm-motor to board-motor map and its signs. The cases of the stage 1 wrist and base nodes,
which tested direction and PWM in the frame; the duty now goes to the board node signed and scaled,
and the sign and the swap are the two things left here."""

import math

import pytest
from rover_arm_control.boards.board_outputs import BoardOutputs, MotorSlot, ServoSlot

pytestmark = pytest.mark.unit


def straight():
    return BoardOutputs(
        {
            "wrist_l": MotorSlot("wrist", "motor1", 1.0),
            "wrist_r": MotorSlot("wrist", "motor2", 1.0),
            "base_1": MotorSlot("base", "motor1", 1.0),
            "base_2": MotorSlot("base", "motor2", 1.0),
        }
    )


def test_each_arm_motor_gives_the_duty_of_its_board_motor():
    outputs = straight()
    assert outputs.duties("wrist", {"wrist_l": 1.0, "wrist_r": -0.5}) == (1.0, -0.5)
    assert outputs.duties("wrist", {"wrist_l": 0.0, "wrist_r": 0.2}) == (0.0, 0.2)
    assert outputs.duties("base", {"base_1": -1.0, "base_2": 0.4}) == (-1.0, 0.4)


def test_the_two_boards_are_in_the_order_of_the_map():
    assert straight().boards == ("wrist", "base")


def test_a_value_the_values_do_not_give_is_zero_and_other_boards_do_not_count():
    outputs = straight()
    assert outputs.duties("wrist", {"base_1": 1.0}) == (0.0, 0.0)
    assert outputs.duties("base", {"wrist_l": 1.0, "base_2": 0.5}) == (0.0, 0.5)


def test_a_sign_turns_one_motor_and_a_swap_is_two_swapped_motor_values():
    outputs = BoardOutputs(
        {
            "wrist_l": MotorSlot("wrist", "motor2", 1.0),
            "wrist_r": MotorSlot("wrist", "motor1", -1.0),
            "base_1": MotorSlot("base", "motor1", 1.0),
            "base_2": MotorSlot("base", "motor2", 1.0),
        }
    )
    assert outputs.duties("wrist", {"wrist_l": 0.25, "wrist_r": 0.5}) == (-0.5, 0.25)
    assert outputs.duties("base", {"base_1": 0.25, "base_2": 0.5}) == (0.25, 0.5)


def test_a_turned_zero_is_a_plain_zero():
    outputs = BoardOutputs({"wrist_l": MotorSlot("wrist", "motor1", -1.0)})
    duties = outputs.duties("wrist", {"wrist_l": 0.0})
    assert duties == (0.0, 0.0)
    assert math.copysign(1.0, duties[0]) == 1.0


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf, 1.01, -1.5])
def test_a_value_that_is_not_a_number_or_outside_minus_one_to_one_gives_no_duties(bad):
    outputs = straight()
    assert outputs.duties("wrist", {"wrist_l": bad}) is None
    assert outputs.duties("base", {"wrist_l": bad}) == (0.0, 0.0)  # another board's motor


def test_a_board_is_at_zero_when_every_one_of_its_motors_is():
    outputs = straight()
    assert outputs.zero("wrist", {})
    assert outputs.zero("wrist", {"wrist_l": 0.0, "base_1": 1.0})
    assert not outputs.zero("wrist", {"wrist_r": 0.001})
    assert not outputs.zero("base", {"base_2": -0.5})
    assert not outputs.zero("wrist", {"wrist_l": math.nan})


def test_a_map_that_would_send_two_motors_to_one_board_motor_is_refused():
    with pytest.raises(ValueError, match="two arm motors drive wrist motor1"):
        BoardOutputs(
            {
                "wrist_l": MotorSlot("wrist", "motor1", 1.0),
                "wrist_r": MotorSlot("wrist", "motor1", 1.0),
            }
        )


@pytest.mark.parametrize(
    "slot,message",
    [
        (MotorSlot("wrist", "motor3", 1.0), "motor1 or motor2"),
        (MotorSlot("wrist", "motor1", 0.5), "1.0 or -1.0"),
        (MotorSlot("wrist", "motor1", 0.0), "1.0 or -1.0"),
    ],
)
def test_a_motor_or_a_sign_that_is_not_one_of_the_two_is_refused(slot, message):
    with pytest.raises(ValueError, match=message):
        BoardOutputs({"wrist_l": slot})


def test_a_board_has_a_servo_only_when_one_sits_on_it():
    slots = {
        "gripper": MotorSlot("gripper", "motor1", 1.0),
        "base_1": MotorSlot("base", "motor1", 1.0),
    }
    outputs = BoardOutputs(slots, {"gripper_servo": ServoSlot("gripper")})
    assert outputs.has_servo("gripper")
    assert not outputs.has_servo("base")
