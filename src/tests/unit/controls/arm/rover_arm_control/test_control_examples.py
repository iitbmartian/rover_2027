"""The usage examples of the plain modules of rover_arm_control are true."""

import doctest

import pytest
from rover_arm_control.boards import board_outputs, command_lock
from rover_arm_control.joint import joint_command, neutral_gate
from rover_arm_control.mode import arm_mode_switch
from rover_arm_control.motion import motion_run

pytestmark = pytest.mark.unit

MODULES = [
    joint_command,
    neutral_gate,
    arm_mode_switch,
    board_outputs,
    command_lock,
    motion_run,
]


@pytest.mark.parametrize("module", MODULES, ids=lambda m: m.__name__)
def test_examples(module):
    result = doctest.testmod(module)
    assert result.attempted and not result.failed
