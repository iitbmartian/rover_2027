"""The stop settings shipped for every target: the brake is manual only and starts released, and
the board health pair has one owner."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles
from rover_drive_control.settings import PackageFiles

pytestmark = pytest.mark.unit

BOARD_HEALTH = "mobility/board_health.yaml"
# (package, file in its config/) -> the board nodes in it that follow the brake
BOARD_FILES = {
    ("rover_actuators", "wheels.yaml"): ("wheel_actuator",),
    ("rover_actuators", "arm.yaml"): (
        "wrist_actuator",
        "base_actuator",
        "odrive_actuator",
    ),
}
# the files of the drive nodes and targets. The board health keys appear in no one of them, except
# in the wheel_boards block of the real target, which takes them over from board_health.yaml.
DRIVE_FILES = (
    ("configs", "mobility/nodes/steering.yaml"),
    ("configs", "mobility/nodes/loops.yaml"),
    ("configs", "mobility/nodes/health.yaml"),
    ("configs", "mobility/targets/real_drive.yaml"),
    ("rover_fakes", "mock_drive.yaml"),
    ("rover_gazebo", "gazebo_drive.yaml"),
    ("rover_unity", "unity_drive.yaml"),
)


def settings(package, name):
    if package == "configs":
        text = ConfigFiles().path(name).read_text()
    else:
        text = (Path(get_package_share_directory(package)) / "config" / name).read_text()
    return {node: block["ros__parameters"] for node, block in yaml.safe_load(text).items()}


def owner(name):
    """The `/**` block of the one file that owns a setting."""
    return settings("configs", name)["/**"]


def test_there_is_no_brake_timeout_file():
    """A silent brake engages nothing: only a person engages the brake."""
    for name in ("mobility/brake_timeout.yaml", "mobility/estop_timeout.yaml"):
        with pytest.raises(FileNotFoundError):
            ConfigFiles().path(name)


def test_the_board_health_pair_has_one_owner_with_the_values_the_boards_had():
    assert owner(BOARD_HEALTH) == {"require_health": True, "health_timeout": 2.0}


@pytest.mark.parametrize("package, name", DRIVE_FILES)
def test_no_drive_file_repeats_the_board_health_pair_or_sets_a_brake_timeout(package, name):
    for node, given in settings(package, name).items():
        keys = (
            ("brake_timeout",)
            if node == "wheel_boards"
            else (
                "brake_timeout",
                "require_health",
                "health_timeout",
            )
        )
        for key in keys:
            assert key not in given, (name, node, key)


@pytest.mark.parametrize("node", ("swerve_kinematics", "wheel_controller"))
def test_every_drive_node_that_follows_the_brake_loads_the_limits_and_its_own_file(node):
    names = [Path(p).name for p in PackageFiles().parameters(node)]
    assert names[0] == "limits.yaml" and len(names) == 2


@pytest.mark.parametrize("package, name", BOARD_FILES)
def test_no_board_node_sets_a_brake_timeout(package, name):
    for node in BOARD_FILES[package, name]:
        assert "brake_timeout" not in settings(package, name)[node]


def test_the_wheel_board_copy_of_health_timeout_equals_the_owner():
    wheel = settings("rover_actuators", "wheels.yaml")["wheel_actuator"]
    assert wheel["health_timeout"] == owner(BOARD_HEALTH)["health_timeout"]


def test_the_brake_starts_released_and_no_target_changes_that():
    assert "start_stopped" not in settings("rover_safety", "brake.yaml")["brake"]
    for package, name in DRIVE_FILES:
        for node, given in settings(package, name).items():
            assert "start_stopped" not in given, (name, node)
