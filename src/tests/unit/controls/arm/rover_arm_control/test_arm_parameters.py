"""arm_boards parameters: the kind of each, the checks and the pairs."""

import math

import pytest
from rover_arm_control.boards.arm_parameters import ArmParameterTable
from rover_node_kit.node.live_changes import LIVE, RESTART

pytestmark = pytest.mark.unit

TABLE = ArmParameterTable.build()
CURRENT = {
    "motors.wrist_l.board": "wrist",
    "motors.wrist_l.motor": "motor1",
    "motors.wrist_r.board": "wrist",
    "motors.wrist_r.motor": "motor2",
    "motors.base_1.board": "base",
    "motors.base_1.motor": "motor1",
    "motors.base_2.board": "base",
    "motors.base_2.motor": "motor2",
}


@pytest.mark.parametrize(
    "name",
    [
        "lock.require_zero_after_stop", "lock.max_command_age", "timing.status_period",
        "timing.health_timeout", "restart_delay",
    ],
)  # fmt: skip
def test_the_lock_and_the_timing_are_live(name):
    assert TABLE.rows[name][0] == LIVE


@pytest.mark.parametrize(
    "name",
    [
        "motors.wrist_l.board", "motors.wrist_l.motor", "motors.base_2.sign",
        "servos.gripper_servo.board", "servos.gripper_servo.invert",
    ],
)  # fmt: skip
def test_the_motor_map_and_the_servos_restart(name):
    assert TABLE.rows[name][0] == RESTART


@pytest.mark.parametrize(
    "changed",
    [
        {"timing.status_period": 0.0},
        {"timing.health_timeout": math.nan},
        {"lock.max_command_age": -1.0},
        {"lock.require_zero_after_stop": 1},
        {"restart_delay": math.inf},
        {"servos.gripper_servo.invert": "yes"},
        {"motors.wrist_l.sign": 0.5},
        {"motors.wrist_l.motor": "motor2"},  # wrist_r drives it
        {"axes.shoulder.gear_ratio": 3.0},  # of arm_joints
    ],
)
def test_a_bad_value_is_refused_with_its_reason(changed):
    assert TABLE.refusal(changed, CURRENT)


def test_values_that_fit_pass_and_a_swap_of_two_motors_is_one_change():
    assert TABLE.refusal({"lock.max_command_age": 0.3}, CURRENT) == ""
    swap = {"motors.wrist_l.motor": "motor2", "motors.wrist_r.motor": "motor1"}
    assert TABLE.refusal(swap, CURRENT) == ""
