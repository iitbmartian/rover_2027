"""configs/mobility/limits.yaml is the one home of the limits: code reads it, none goes above."""

import re
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles
from rover_drive_kinematics.swerve.swerve_limits import SwerveLimits
from rover_fakes.wheels.wheel_board import FakeWheelBoard
from rover_node_kit.values.rover_values import RoverValues
from rover_teleop.launching.teleop_files import TeleopFiles
from rover_test_utils import yaml_parameters

LIMITS = RoverValues.limits()
# a limit that must not go above the file, and one that must not go below (a radius)
LOWER_ONLY = {"min_turn_radius"}
CONFIGS = [
    ConfigFiles().path("mobility/nodes/steering.yaml"),
    ConfigFiles().path("mobility/targets/real_drive.yaml"),
    *(
        Path(get_package_share_directory(pkg)) / "config" / name
        for pkg, name in [
            ("rover_teleop", "contexts/drive.yaml"),
            ("rover_fakes", "mock_drive.yaml"),
            ("rover_gazebo", "gazebo_drive.yaml"),
            ("rover_unity", "unity_drive.yaml"),
        ]
    ),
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
    assert FakeWheelBoard("fl").limit_angle <= LIMITS["steer_limit"]


# the front end that each operator input node of rover_teleop starts: its device files
FRONT_ENDS = {"teleop_rover": "keyboard", "teleop_rover_gui": "keyboard", "teleop_joy": "xbox"}


def steer_sweep(node, device):
    """max_steer_rate the node ends with, from the files its launch file loads (a later wins)."""
    found = None
    for path in TeleopFiles(device).list():
        found = yaml_parameters(path, node).get("max_steer_rate", found)
    return found


@pytest.mark.unit
@pytest.mark.parametrize("node,device", FRONT_ENDS.items())
def test_the_steer_sweep_of_the_keys_is_within_the_solvers_ceiling(node, device):
    ceiling = yaml_parameters(CONFIGS[0], "swerve_kinematics")["explicit_max_steer_rate"]
    sweep = steer_sweep(node, device)
    assert sweep is not None, f"{node} has no max_steer_rate in the files of its launch file"
    assert sweep <= ceiling
    assert SwerveLimits().explicit_max_steer_rate >= sweep


@pytest.mark.unit
def test_the_description_allows_the_steer_limit():
    """The URDF joints and the ros2_control commands of the steering reach exactly steer_limit."""
    urdf = Path(get_package_share_directory("rover_description")) / "urdf"
    body = (urdf / "rover_body.xacro").read_text()
    control = (urdf / "rover_ros2_control.xacro").read_text()
    steer = control.split('name="steer_joint"')[1]
    control = steer.split('<command_interface name="position">')[1].split("</command_interface>")[0]
    uppers = re.findall(r'<limit lower="-([\d.]+)" upper="([\d.]+)" effort="500.0"', body)
    bounds = re.findall(r'<param name="(?:min|max)">-?([\d.]+)</param>', control)
    assert len(uppers) == 4 and bounds
    values = {float(v) for pair in uppers for v in pair} | {float(v) for v in bounds}
    assert all(v == pytest.approx(LIMITS["steer_limit"]) for v in values)
