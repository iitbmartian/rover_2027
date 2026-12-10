"""The usage examples of the plain modules of rover_teleop are true."""

import doctest

import pytest
from rover_drive_kinematics.angles import slew_limiter
from rover_teleop.arm import arm_keys
from rover_teleop.channels import idle_gate
from rover_teleop.input import joy_frame, stale_input
from rover_teleop.keyboard import escape_filter, key_state
from rover_teleop.mapping import context_switch, learned_modes, teleop_context
from rover_teleop.shaping import (
    axis_shaper,
    centre_gate,
    dead_man,
    edge_detector,
    speed_scale,
)

pytestmark = pytest.mark.unit

MODULES = [
    idle_gate,
    joy_frame,
    stale_input,
    arm_keys,
    escape_filter,
    key_state,
    context_switch,
    learned_modes,
    teleop_context,
    axis_shaper,
    centre_gate,
    dead_man,
    edge_detector,
    slew_limiter,
    speed_scale,
]


@pytest.mark.parametrize("module", MODULES, ids=lambda m: m.__name__)
def test_examples(module):
    result = doctest.testmod(module)
    assert result.attempted and not result.failed
