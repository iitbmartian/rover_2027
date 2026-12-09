"""The stop settings shipped for every target: start released, and a missing e-stop stops."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles

pytestmark = pytest.mark.unit

# (package, file in its config/; package "configs": file below configs/) -> the nodes in it
# that stop something on safety/estop
FOLLOWERS = {
    ("configs", "mobility/nodes/steering.yaml"): ("swerve_kinematics",),
    ("configs", "mobility/nodes/loops.yaml"): ("wheel_controller",),
    ("rover_actuators", "real_drive.yaml"): ("drive_actuator",),
    ("rover_actuators", "wheels.yaml"): ("wheel_actuator",),
    ("rover_actuators", "arm.yaml"): (
        "wrist_actuator",
        "base_actuator",
        "gripper_actuator",
        "odrive_actuator",
    ),
}
TARGETS = (
    ("rover_fakes", "mock.yaml"),
    ("rover_gazebo", "gazebo_drive.yaml"),
    ("rover_unity", "unity_drive.yaml"),
    ("rover_actuators", "real_drive.yaml"),
)


def settings(package, name):
    if package == "configs":
        text = ConfigFiles().path(name).read_text()
    else:
        text = (Path(get_package_share_directory(package)) / "config" / name).read_text()
    return {node: block["ros__parameters"] for node, block in yaml.safe_load(text).items()}


@pytest.mark.parametrize("package, name", FOLLOWERS)
def test_every_stop_node_counts_a_silent_estop_as_engaged(package, name):
    given = settings(package, name)
    for node in FOLLOWERS[package, name]:
        assert given[node]["estop_timeout"] == 1.5, node


def test_the_estop_starts_released_and_no_target_changes_that():
    assert settings("rover_safety", "estop.yaml")["estop"]["start_stopped"] is False
    for package, name in TARGETS:
        for node, given in settings(package, name).items():
            assert "start_stopped" not in given, (name, node)
            assert given.get("estop_timeout", 1.5) == 1.5, (name, node)
