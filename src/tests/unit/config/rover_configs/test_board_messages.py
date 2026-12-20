"""board_messages: which fields of the board messages boards.yaml may name."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.board_messages import COMMAND, FLAGS, MOTOR_STATE, STATE  # noqa: E402

pytestmark = pytest.mark.unit

SENSOR_FIELDS = ("board_time", "encoder", "magnetic_encoder", "imu.gyro_rate")
REMOVED = ("angle", "velocity", "position_estimate")


@pytest.mark.parametrize("motor", ("motor1", "motor2"))
@pytest.mark.parametrize("name", SENSOR_FIELDS)
def test_a_frame_field_may_fill_a_motor_sensor_field(motor, name):
    assert f"{motor}.{name}" in STATE["stm32"]


def test_the_servo_board_has_the_sensor_fields_of_one_motor_only():
    assert {f"motor1.{name}" for name in MOTOR_STATE} == set(STATE["stm32_servo"])


@pytest.mark.parametrize("name", REMOVED)
def test_a_value_the_stm32_boards_do_not_compute_has_no_field(name):
    ours = STATE["stm32"] | STATE["stm32_servo"]
    assert not any(field.endswith(name) for field in ours)


def test_the_current_and_the_limit_switches_stay():
    assert {"current", "limit1", "limit2"} <= set(MOTOR_STATE)


def test_only_a_servo_board_command_carries_a_servo_position():
    assert "servo" in COMMAND["stm32_servo"]
    assert "servo" not in COMMAND["stm32"] and "servo" not in COMMAND["odrive"]


def test_an_odrive_reports_its_estimates_and_takes_a_velocity_or_a_position_but_no_estop():
    assert {"position_estimate", "velocity_estimate"} <= STATE["odrive"]
    assert {"input_velocity", "input_position", "velocity_feedforward"} <= COMMAND["odrive"]
    assert "estop" not in COMMAND["odrive"]
    assert "clear_errors" in FLAGS
