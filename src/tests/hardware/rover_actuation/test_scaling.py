"""Every adapter rescales the same effort, -1 to 1, with its own deadband and largest duty."""

import math

import pytest
from rclpy.parameter import Parameter
from rover_actuation.adapter import AdapterNode
from rover_actuation.motor import shape_duty
from rover_ros_utils.topics import JOINTS

pytestmark = pytest.mark.ros


@pytest.mark.parametrize("u", [0.0, 0.0004, -0.37, 1.0, -1.0])
def test_a_neutral_scaling_passes_the_effort_unchanged(u):
    assert shape_duty(u) == u


def test_a_deadband_and_a_cap_rescale_the_effort():
    assert shape_duty(0.5, 0.05, 0.9) == pytest.approx(0.475)
    assert shape_duty(0.0011, 0.05, 0.9) == pytest.approx(0.05, abs=1e-3)
    assert shape_duty(-1.0, 0.05, 0.9) == pytest.approx(-0.9)
    assert shape_duty(0.0, 0.05, 0.9) == 0.0
    assert shape_duty(math.nan, 0.05, 0.9) == 0.0


def test_the_cap_scales_the_effort_instead_of_clipping_it():
    # with max_duty 0.4 an effort of 0.5 and of 1 must differ, so the controller sees headroom
    assert shape_duty(0.5, 0.0, 0.4) == pytest.approx(0.2)
    assert shape_duty(1.0, 0.0, 0.4) == pytest.approx(0.4)
    assert shape_duty(0.9, 0.05, 0.9) < shape_duty(1.0, 0.05, 0.9)


def adapter(**values):
    overrides = [Parameter(name, value=value) for name, value in values.items()]
    return AdapterNode("some_adapter", parameter_overrides=overrides)


def test_one_joint_can_have_its_own_deadband(ros):
    node = adapter(**{"deadband": 0.1, "joints.fl_drive.deadband": 0.2})
    try:
        assert node.deadband["fl_drive"] == 0.2
        assert all(node.deadband[j] == 0.1 for j in JOINTS if j != "fl_drive")
        assert node.duty("fl_drive", 0.5) == pytest.approx(0.6)
    finally:
        node.destroy_node()


@pytest.mark.parametrize("name,value", [("max_duty", 1.5), ("max_duty", 0.0), ("deadband", 1.0)])
def test_bad_scaling_is_refused_by_name(ros, name, value):
    with pytest.raises(ValueError, match=name):
        adapter(**{name: value})


def test_a_deadband_at_or_above_max_duty_is_refused_by_name(ros):
    with pytest.raises(ValueError, match="deadband"):
        adapter(**{"max_duty": 0.4, "deadband": 0.4})
    with pytest.raises(ValueError, match="joints.fl_drive.deadband"):
        adapter(**{"max_duty": 0.4, "joints.fl_drive.deadband": 0.5})


@pytest.mark.parametrize("name", ["effort_timeout", "source_timeout"])
def test_a_zero_timeout_is_refused_by_name(ros, name):
    with pytest.raises(ValueError, match=name):
        adapter(**{name: 0.0})
