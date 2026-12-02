"""A value that two files must agree on has one home, and the other copy is proved equal to it."""

import re
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_ros_utils.wheels import CAN_ORDER, WHEELS

pytestmark = pytest.mark.unit

ACTUATION = Path(get_package_share_directory("rover_actuation"))
CAN = Path(get_package_share_directory("rover_can"))
SRC = Path(__file__).resolve().parents[3]  # the src folder of the repository


def config(name):
    return yaml.safe_load((ACTUATION / "config" / name).read_text())


def params(name, node):
    return config(name)[node]["ros__parameters"]


def can_bus():
    return yaml.safe_load((CAN / "config" / "can_bus.yaml").read_text())["can_bus"][
        "ros__parameters"
    ]


def test_wheel_orders_of_the_targets():
    assert params("gazebo_mobility.yaml", "gazebo_adapter")["command_order"] == list(WHEELS)
    assert params("unity.yaml", "unity_adapter")["command_order"] == list(WHEELS)
    assert params("real_drive.yaml", "can_adapter")["command_order"] == list(CAN_ORDER)


def test_the_can_files_list_the_wheels_in_the_can_order():
    assert list(params("wheels.yaml", "wheel")["node_id"]) == list(CAN_ORDER)
    assert can_bus()["devices"][:4] == list(CAN_ORDER)
    assert list(can_bus()["device"])[:4] == list(CAN_ORDER)


def test_the_cpp_node_has_the_can_order():
    hpp = (SRC / "hardware/rover_actuation/include/rover_actuation/wheel_logic.hpp").read_text()
    names = re.search(r"kWheelNames\{([^}]*)\}", hpp).group(1)
    assert re.findall(r'"(\w+)"', names) == list(CAN_ORDER)
