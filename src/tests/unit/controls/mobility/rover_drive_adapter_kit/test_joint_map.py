"""JointMap: a simulated joint to a wheel joint."""

import pytest
from rover_drive_adapter_kit.emulation.joint_map import JointMap

pytestmark = pytest.mark.unit


def test_a_steering_map_adds_its_offset_and_a_rate_does_not():
    joint = JointMap("fl_steer", "FLE", "joint_states", sign=-1.0, offset=0.5)
    assert joint.value(0.25) == pytest.approx(0.25)
    assert joint.rate(0.25) == pytest.approx(-0.25)
    assert JointMap("fl_drive", "FLW", "t").field == "velocity"
