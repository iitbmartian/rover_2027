"""The signs of the duty motors come from configs/arm/boards.yaml, the one place they are set."""

import pytest
from rover_arm_control.joint.legacy_signs import LegacySigns

pytestmark = pytest.mark.unit

FILE = """
arm_boards:
  ros__parameters:
    motors:
      wrist_l: {board: wrist, motor: motor1, sign: 1.0}
      wrist_r: {board: wrist, motor: motor2, sign: -1.0}
      base_1: {board: base, motor: motor1, sign: 1.0}
      base_2: {board: base, motor: motor2, sign: 1.0}
"""


def test_each_duty_motor_gives_its_sign(tmp_path):
    path = tmp_path / "boards.yaml"
    path.write_text(FILE)
    assert LegacySigns(path).read() == {
        "wrist_l": 1.0,
        "wrist_r": -1.0,
        "base_1": 1.0,
        "base_2": 1.0,
    }


def test_the_installed_boards_file_gives_the_four_signs():
    from rover_configs import ConfigFiles

    signs = LegacySigns(ConfigFiles().path("arm/boards.yaml")).read()
    assert set(signs) == {"wrist_l", "wrist_r", "base_1", "base_2"}
    assert set(signs.values()) <= {1.0, -1.0}
