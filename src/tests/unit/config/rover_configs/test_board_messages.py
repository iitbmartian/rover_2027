"""board_messages: boards.yaml may fill the motor sensor fields of the state (issue 164)."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.board_messages import MOTOR_STATE, STATE  # noqa: E402

pytestmark = pytest.mark.unit

SENSOR_FIELDS = ("board_time", "encoder", "magnet", "rate")


@pytest.mark.parametrize("motor", ("motor1", "motor2"))
@pytest.mark.parametrize("name", SENSOR_FIELDS)
def test_a_frame_field_may_fill_a_motor_sensor_field(motor, name):
    assert f"{motor}.{name}" in STATE["stm32"]


def test_the_old_motor_fields_stay():
    assert {"angle", "velocity", "current", "limit1", "limit2"} <= set(MOTOR_STATE)
