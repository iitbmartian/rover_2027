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
    "axes.elbow.min_position": 0.0,
    "axes.elbow.max_position": 1.0,
}


@pytest.mark.parametrize(
    "name",
    [
        "lock.require_zero_after_stop", "lock.max_command_age", "axes.shoulder.max_velocity",
        "axes.elbow.min_position", "axes.elbow.max_position", "timing.status_timeout",
        "timing.mode_resend_period", "timing.start_retry_period", "timing.unheard_warning",
        "timing.health_timeout", "restart_delay",
    ],
)  # fmt: skip
def test_the_lock_the_limits_and_the_timing_are_live(name):
    assert TABLE.rows[name][0] == LIVE


@pytest.mark.parametrize(
    "name",
    [
        "motors.wrist_l.board", "motors.wrist_l.motor", "motors.base_2.sign",
        "axes.shoulder.board", "axes.shoulder.gear_ratio", "axes.elbow.zero_offset_turns",
        "axes.elbow.invert", "odrive.closed_loop_state", "odrive.max_feedforward",
        "odrive.success_result",
    ],
)  # fmt: skip
def test_the_motor_map_the_gear_the_offsets_the_inverts_and_the_odrive_numbers_restart(name):
    assert TABLE.rows[name][0] == RESTART


@pytest.mark.parametrize(
    "changed",
    [
        {"axes.elbow.max_position": -1.0},
        {"axes.elbow.min_position": 2.0},
        {"timing.status_timeout": 0.0},
        {"timing.health_timeout": math.nan},
        {"lock.max_command_age": -1.0},
        {"lock.require_zero_after_stop": 1},
        {"restart_delay": math.inf},
        {"axes.shoulder.gear_ratio": 0.0},
        {"axes.shoulder.invert": "yes"},
        {"motors.wrist_l.sign": 0.5},
        {"motors.wrist_l.motor": "motor2"},  # wrist_r drives it
        {"odrive.velocity_mode": 300},
        {"odrive.max_feedforward": -1.0},
        {"axes.unknown.gear_ratio": 3.0},
    ],
)
def test_a_bad_value_is_refused_with_its_reason(changed):
    assert TABLE.refusal(changed, CURRENT)


def test_values_that_fit_pass_and_a_swap_of_two_motors_is_one_change():
    assert TABLE.refusal({"axes.elbow.max_position": 3.0}, CURRENT) == ""
    swap = {"motors.wrist_l.motor": "motor2", "motors.wrist_r.motor": "motor1"}
    assert TABLE.refusal(swap, CURRENT) == ""
