"""rover_limits.yaml is the one home of the limits: code reads it, nothing goes above it."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_actuators.fake_wheels_node import PARAMETERS as FAKE_WHEELS
from rover_kinematics.swerve import SwerveLimits
from rover_mobility.core import TeleopCore
from rover_ros_utils.rover_config import rover_limits

LIMITS = rover_limits()
# a limit that must not go above the file, and one that must not go below (a radius)
LOWER_ONLY = {"min_turn_radius"}
CONFIGS = [
    Path(get_package_share_directory(pkg)) / "config" / name
    for pkg, name in [
        ("rover_mobility", "mobility.yaml"),
        ("rover_mobility", "teleop.yaml"),
        ("rover_actuators", "mock.yaml"),
        ("rover_actuators", "gazebo_mobility.yaml"),
        ("rover_actuators", "unity.yaml"),
        ("rover_actuators", "real_drive.yaml"),
        ("rover_sensors", "real_drive.yaml"),
    ]
]


def within(name, value):
    return value >= LIMITS[name] if name in LOWER_ONLY else value <= LIMITS[name]


def named_values(blocks):
    """(node, name, value) of every parameter whose name is a limit of the shared file."""
    for node, block in (blocks or {}).items():
        for name, value in ((block or {}).get("ros__parameters") or {}).items():
            if name in LIMITS:
                yield node, name, value
            if name in ("explicit_max_steer_angle",):
                yield node, "steer_limit", value


@pytest.mark.unit
@pytest.mark.parametrize("path", CONFIGS, ids=[f"{p.parts[-3]}-{p.name}" for p in CONFIGS])
def test_no_settings_file_is_above_the_shared_limits(path):
    for node, name, value in named_values(yaml.safe_load(path.read_text())):
        assert within(name, value), f"{path.name} {node}.{name} = {value}, shared {LIMITS[name]}"


@pytest.mark.unit
def test_the_steering_solver_defaults_are_the_shared_limits():
    defaults = vars(SwerveLimits())
    assert {name: defaults[name] for name in LIMITS} == LIMITS
    assert defaults["explicit_max_steer_angle"] <= LIMITS["steer_limit"]


@pytest.mark.unit
def test_the_simulated_wheels_turn_no_further_than_the_steer_limit():
    assert FAKE_WHEELS["steer_limit"] <= LIMITS["steer_limit"]


@pytest.mark.unit
def test_the_steer_sweep_of_the_keys_is_within_the_solvers_ceiling():
    teleop = yaml.safe_load(CONFIGS[1].read_text())
    mobility = yaml.safe_load(CONFIGS[0].read_text())["swerve_kinematics"]["ros__parameters"]
    ceiling = mobility["explicit_max_steer_rate"]
    for node in ("teleop_rover", "teleop_rover_gui", "teleop_joy"):
        assert teleop[node]["ros__parameters"]["max_steer_rate"] <= ceiling
    assert (
        SwerveLimits().explicit_max_steer_rate
        >= teleop["teleop_rover"]["ros__parameters"]["max_steer_rate"]
    )


@pytest.mark.ros
def test_the_keyboard_defaults_are_the_shared_limits(ros):
    node = TeleopCore()
    try:
        for name in ("max_speed", "max_yaw_rate", "max_spin_rate"):
            assert node.get_parameter(name).value == LIMITS[name]
    finally:
        node.destroy_node()
