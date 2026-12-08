"""The stop settings shipped for every target: start stopped, and a missing e-stop stops."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

pytestmark = pytest.mark.unit

# file -> the nodes in it that stop something on mobility/estop
FOLLOWERS = {
    ("rover_drive_control", "mobility.yaml"): ("swerve_kinematics", "wheel_controller"),
    ("rover_actuators", "real_drive.yaml"): ("drive_actuator",),
    ("rover_actuators", "arm.yaml"): (
        "wrist_actuator",
        "base_actuator",
        "gripper_actuator",
        "odrive_actuator",
    ),
}
TARGETS = ("mock.yaml", "gazebo_mobility.yaml", "unity.yaml", "real_drive.yaml")


def settings(package, name):
    text = (Path(get_package_share_directory(package)) / "config" / name).read_text()
    return {node: block["ros__parameters"] for node, block in yaml.safe_load(text).items()}


@pytest.mark.parametrize("package, name", FOLLOWERS)
def test_every_stop_node_counts_a_silent_estop_as_engaged(package, name):
    given = settings(package, name)
    for node in FOLLOWERS[package, name]:
        assert given[node]["estop_timeout"] == 1.5, node


def test_the_estop_starts_engaged_and_no_target_changes_that():
    assert settings("rover_drive_control", "mobility.yaml")["estop"]["start_stopped"] is True
    for name in TARGETS:
        for node, given in settings("rover_actuators", name).items():
            assert "start_stopped" not in given, (name, node)
            assert given.get("estop_timeout", 1.5) == 1.5, (name, node)
