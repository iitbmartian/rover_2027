"""The interface name rule finds a wrong name, a wrong type and a wrong publisher."""

import sys
from pathlib import Path

import pytest

LINT = Path(__file__).resolve().parents[1] / "lint"
sys.path.insert(0, str(LINT))
from interface_check import LIST, REPO, InterfaceCheck, InterfaceList  # noqa: E402

pytestmark = pytest.mark.unit


@pytest.fixture
def names():
    return InterfaceList.load(REPO / LIST)


def test_the_repository_agrees_with_the_list():
    assert InterfaceCheck(REPO).problems() == []


def test_an_old_name_and_a_wrong_type_are_found(names):
    assert names.name_problems("/mobility/brake") != []
    assert names.name_problems("safety/brake", "std_msgs/msg/String") != []
    assert names.name_problems("/safety/brake", "std_msgs/msg/Bool") == []
    assert names.name_problems("cmd_vel_smoothed") == []


def test_a_second_publisher_of_cmd_vel_is_found(names):
    endpoint = ("/cmd_vel", "teleop_joy", "publishers", "geometry_msgs/msg/TwistStamped")
    assert "cmd_vel: teleop_joy may not publish it" in names.graph_problems([endpoint])


def test_the_drive_names_file_of_configs_is_read(tmp_path):
    (tmp_path / LIST).parent.mkdir(parents=True)
    (tmp_path / LIST).write_text((REPO / LIST).read_text(encoding="utf-8"), encoding="utf-8")
    drive = tmp_path / "configs" / "mobility" / "names.yaml"
    drive.parent.mkdir(parents=True)
    drive.write_text("names:\n  brake: /mobility/brake\n", encoding="utf-8")
    problems = InterfaceCheck(tmp_path).problems()
    assert problems and problems[0].startswith("configs/mobility/names.yaml: ")


def test_a_pattern_under_a_prefix_must_match_a_listed_name_of_its_type(names):
    assert names.name_problems("mobility/*", "rover_msgs/msg/DriveStatus") == []
    assert names.name_problems("safety/*", "std_msgs/msg/Bool") == []
    assert names.name_problems("safety/*", "std_msgs/msg/String") != []
    assert names.name_problems("safety/*/x", "std_msgs/msg/Bool") != []
    assert names.name_problems("mobility/*") == []


def test_a_pattern_outside_the_prefixes_is_skipped(names):
    assert names.name_problems("can/*/tx", "rover_msgs/msg/CanFrame") == []
