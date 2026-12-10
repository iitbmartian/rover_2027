"""The stop settings shipped for every target: start released, one owner for each timeout."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles
from rover_drive_control.settings import ESTOP_FILE, ESTOP_FOLLOWERS, EXTRA_FILES, PackageFiles

pytestmark = pytest.mark.unit

BOARD_HEALTH = "mobility/board_health.yaml"
# (package, file in its config/) -> the nodes in it that keep a timeout of their own:
# the arm and the wheel boards.
OWN_TIMEOUT = {
    ("rover_actuators", "wheels.yaml"): ("wheel_actuator",),
    ("rover_actuators", "arm.yaml"): (
        "wrist_actuator",
        "base_actuator",
        "gripper_actuator",
        "odrive_actuator",
    ),
}
# the files of the drive nodes and targets. The two owners' keys appear in no one of them.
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


def test_the_estop_timeout_has_one_owner_with_the_value_the_nodes_had():
    assert owner(ESTOP_FILE) == {"estop_timeout": 1.5}


def test_the_board_health_pair_has_one_owner_with_the_values_the_boards_had():
    assert owner(BOARD_HEALTH) == {"require_health": True, "health_timeout": 2.0}


@pytest.mark.parametrize("package, name", DRIVE_FILES)
def test_no_drive_file_repeats_a_timeout_of_the_two_owners(package, name):
    for node, given in settings(package, name).items():
        for key in ("estop_timeout", "require_health", "health_timeout"):
            assert key not in given, (name, node, key)


@pytest.mark.parametrize("node", ESTOP_FOLLOWERS)
def test_every_drive_node_that_follows_the_estop_loads_the_one_file(node):
    files = PackageFiles().parameters(node)
    names = [Path(p).name for p in files]
    extra = len(EXTRA_FILES.get(node, ()))  # loaded after the node's own file
    assert names[:2] == ["limits.yaml", "estop_timeout.yaml"] and len(names) == 3 + extra


def test_the_drive_nodes_that_only_show_the_state_load_no_timeout():
    for node in ("mobility_health", "wheel_odometry", "model_joints"):
        assert "estop_timeout.yaml" not in [Path(p).name for p in PackageFiles().parameters(node)]


@pytest.mark.parametrize("package, name", OWN_TIMEOUT)
def test_the_arm_and_wheel_boards_keep_a_timeout_equal_to_the_owner(package, name):
    for node in OWN_TIMEOUT[package, name]:
        assert settings(package, name)[node]["estop_timeout"] == owner(ESTOP_FILE)["estop_timeout"]


def test_the_wheel_board_copy_of_health_timeout_equals_the_owner():
    wheel = settings("rover_actuators", "wheels.yaml")["wheel_actuator"]
    assert wheel["health_timeout"] == owner(BOARD_HEALTH)["health_timeout"]


def test_the_estop_starts_released_and_no_target_changes_that():
    assert settings("rover_safety", "estop.yaml")["estop"]["start_stopped"] is False
    for package, name in DRIVE_FILES:
        for node, given in settings(package, name).items():
            assert "start_stopped" not in given, (name, node)
