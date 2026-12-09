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
    assert names.name_problems("/mobility/estop") != []
    assert names.name_problems("safety/estop", "std_msgs/msg/String") != []
    assert names.name_problems("/safety/estop", "std_msgs/msg/Bool") == []
    assert names.name_problems("cmd_vel_smoothed") == []


def test_a_second_publisher_of_cmd_vel_is_found(names):
    endpoint = ("/cmd_vel", "teleop_joy", "publishers", "geometry_msgs/msg/TwistStamped")
    assert "cmd_vel: teleop_joy may not publish it" in names.graph_problems([endpoint])
