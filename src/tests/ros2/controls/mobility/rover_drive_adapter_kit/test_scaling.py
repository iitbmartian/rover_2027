"""Every adapter rescales the same effort, -1 to 1, with its own deadband and largest duty."""

import math
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_drive_adapter_kit.adapter_node import AdapterNode
from rover_drive_adapter_kit.command.duty_shaper import DutyShaper
from rover_drive_joints.joint_names import JOINTS
from rover_test_utils import file_overrides

pytestmark = pytest.mark.ros


@pytest.mark.parametrize("u", [0.0, 0.0004, -0.37, 1.0, -1.0])
def test_a_neutral_scaling_passes_the_effort_unchanged(u):
    assert DutyShaper.shape(u) == u


def test_a_deadband_and_a_cap_rescale_the_effort():
    assert DutyShaper.shape(0.5, 0.05, 0.9) == pytest.approx(0.475)
    assert DutyShaper.shape(0.0011, 0.05, 0.9) == pytest.approx(0.05, abs=1e-3)
    assert DutyShaper.shape(-1.0, 0.05, 0.9) == pytest.approx(-0.9)
    assert DutyShaper.shape(0.0, 0.05, 0.9) == 0.0
    assert DutyShaper.shape(math.nan, 0.05, 0.9) == 0.0


def test_the_cap_scales_the_effort_instead_of_clipping_it():
    # with max_duty 0.4 an effort of 0.5 and of 1 must differ, so the controller sees headroom
    assert DutyShaper.shape(0.5, 0.0, 0.4) == pytest.approx(0.2)
    assert DutyShaper.shape(1.0, 0.0, 0.4) == pytest.approx(0.4)
    assert DutyShaper.shape(0.9, 0.05, 0.9) < DutyShaper.shape(1.0, 0.05, 0.9)


MOCK = Path(get_package_share_directory("rover_fakes")) / "config" / "mock_drive.yaml"


def adapter(**values):
    overrides = file_overrides("mock_adapter", MOCK, **values)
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


def _toggles(duties):
    return sum(1 for a, b in zip(duties, duties[1:], strict=False) if (a == 0.0) != (b == 0.0))


NOISY = [0.0009, 0.0012, 0.0008, 0.0013, 0.0007, 0.0014] * 5


def test_a_parked_wheel_with_a_noisy_small_effort_does_not_chatter(ros):
    # the mock's thresholds are the plain cut at 1e-3: noise across it flips the duty every tick
    node = adapter(deadband=0.05, max_duty=0.9, start_effort=0.002, stop_effort=0.0005)
    try:
        duties = [node.duty("fl_drive", u) for u in NOISY]
        assert _toggles(duties) == 0
        # a real effort starts it, a small one then keeps it, zero stops it
        assert node.duty("fl_drive", 0.01) > 0.05
        assert node.duty("fl_drive", 0.001) > 0.0
        assert node.duty("fl_drive", 0.0003) == 0.0
    finally:
        node.destroy_node()


def test_the_hysteresis_is_kept_per_joint(ros):
    node = adapter(deadband=0.05, max_duty=0.9, start_effort=0.01, stop_effort=0.001)
    try:
        node.duty("fl_drive", 0.5)
        assert node.duty("fl_drive", 0.005) > 0.0
        assert node.duty("fr_drive", 0.005) == 0.0
    finally:
        node.destroy_node()


def test_the_default_thresholds_keep_the_plain_cut(ros):
    node = adapter(deadband=0.05, max_duty=0.9)
    try:
        for u in (0.0, 0.0005, 0.0011, -0.0011, 0.3, -1.0, 0.0):
            assert node.duty("fl_drive", u) == DutyShaper.shape(u, 0.05, 0.9)
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "values", [{"start_effort": 0.001, "stop_effort": 0.002}, {"stop_effort": -1.0}]
)
def test_bad_thresholds_are_refused_by_name(ros, values):
    with pytest.raises(ValueError, match="stop_effort"):
        adapter(**values)
