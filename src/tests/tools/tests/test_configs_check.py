import shutil
from pathlib import Path

import configs_check
import pytest

pytestmark = pytest.mark.unit
REPO = Path(__file__).resolve().parents[4]

DEMO = "demo:\n  ros__parameters:\n    node_id: 3\n    bitrate: 250000\n"


def copy_configs(tmp_path):
    shutil.copytree(
        REPO / "configs", tmp_path / "configs", ignore=shutil.ignore_patterns("__pycache__")
    )
    return tmp_path


def test_the_repository_passes():
    assert configs_check.ConfigsCheck(REPO).problems() == []


@pytest.mark.parametrize("folder", ["mobility", "safety"])
def test_the_mobility_and_safety_folders_are_ignored(tmp_path, folder):
    root = copy_configs(tmp_path)
    file = root / "configs" / folder / "demo.yaml"
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(DEMO)
    assert configs_check.ConfigsCheck(root).problems() == []


def test_a_load_error_is_a_problem(tmp_path):
    root = copy_configs(tmp_path)
    (root / "configs" / "can" / "boards.yaml").unlink()
    found = configs_check.ConfigsCheck(root).problems()
    assert len(found) == 1 and "boards.yaml" in found[0]


def test_an_inconsistency_is_a_problem(tmp_path):
    root = copy_configs(tmp_path)
    boards = root / "configs" / "can" / "boards.yaml"
    boards.write_text(boards.read_text().replace("node_id: 2\n", "node_id: 1\n"))
    assert any("node_id 1" in p for p in configs_check.ConfigsCheck(root).problems())


def test_a_board_topic_in_the_names_file_is_a_problem(tmp_path):
    root = copy_configs(tmp_path)
    names = root / "configs" / "can" / "names.yaml"
    names.write_text(
        names.read_text()
        + "\nfake_wheels_again:\n  ros__parameters:\n    rx_topic: can/{device}/rx\n"
    )
    found = configs_check.ConfigsCheck(root).problems()
    assert any("names.yaml" in p and "rx_topic" in p and "defaults.topics" in p for p in found)


@pytest.mark.parametrize(
    ("block", "what"),
    [
        ("node_id: 3", "node_id"),
        ("bitrate: 250000", "bitrate"),
        ("pwm_max: 255", "pwm_max"),
        ("heartbeat_timeout: 0.5", "heartbeat_timeout"),
        ("command: {type: 18, length: 4}", "frame"),
        ("quad: {offset: 0, type: uint16, scale: 1.0}", "field layout"),
        ("channel: can0", "channel"),
    ],
)
def test_a_can_setting_in_a_package_file_is_a_problem(tmp_path, block, what):
    root = copy_configs(tmp_path)
    file = root / "src" / "hardware" / "demo" / "config" / "demo.yaml"
    file.parent.mkdir(parents=True)
    file.write_text(f"demo:\n  ros__parameters:\n    {block}\n")
    found = configs_check.ConfigsCheck(root).problems()
    assert len(found) == 1 and "demo.yaml" in found[0] and what in found[0]


def test_an_interface_name_in_code_is_a_problem(tmp_path):
    root = copy_configs(tmp_path)
    file = root / "src" / "hardware" / "demo" / "launch" / "demo.launch.py"
    file.parent.mkdir(parents=True)
    file.write_text('BUS = "can0"\n')
    found = configs_check.ConfigsCheck(root).problems()
    assert len(found) == 1 and "demo.launch.py:1" in found[0]


def test_other_settings_pass(tmp_path):
    root = copy_configs(tmp_path)
    file = root / "src" / "hardware" / "demo" / "config" / "demo.yaml"
    file.parent.mkdir(parents=True)
    file.write_text("demo:\n  ros__parameters:\n    command_timeout: 0.5\n    channel: left\n")
    assert configs_check.ConfigsCheck(root).problems() == []


@pytest.mark.parametrize(
    "where",
    [
        "src/hardware/demo/config/demo.yaml",
        "src/hardware/demo/src/demo_gripper.cpp",
        "docs/hardware/actuators.md",
        ".claude/skills/ros2/skills/nodes/SKILL.md",
    ],
)
def test_the_gripper_outside_its_homes_is_a_problem(tmp_path, where):
    root = copy_configs(tmp_path)
    file = root / where
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text("the Gripper board\n")
    found = configs_check.ConfigsCheck(root).problems()
    assert len(found) == 1 and where in found[0] and "gripper" in found[0]


@pytest.mark.parametrize(
    "where",
    [
        "firmware/stm32/Blackpill_Gripper_Node/Core/Src/main.c",
        "docs/plans/2026-12-14-demo.md",
        "docs/test-reports/2026-12-09-demo.md",
        ".claude/skills/firmware/skills/stm32-change/SKILL.md",
    ],
)
def test_the_gripper_in_its_homes_passes(tmp_path, where):
    root = copy_configs(tmp_path)
    file = root / where
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text("the gripper board\n")
    assert configs_check.ConfigsCheck(root).problems() == []
