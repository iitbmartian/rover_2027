"""The usage examples of the modules of rover_arm_kinematics are true."""

import doctest

import pytest
from rover_arm_kinematics.joints import arm_axes
from rover_arm_kinematics.mixing import motor_split, wrist_mix
from rover_arm_kinematics.path import arm_planner

pytestmark = pytest.mark.unit

MODULES = [arm_axes, motor_split, wrist_mix, arm_planner]


@pytest.mark.parametrize("module", MODULES, ids=lambda m: m.__name__)
def test_examples(module):
    result = doctest.testmod(module)
    assert result.attempted and not result.failed
