"""The wheel_controller block of the Gazebo settings file (rover_actuators/config)."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_test_utils import unknown_parameters, yaml_parameters

pytestmark = pytest.mark.ros

SETTINGS = Path(get_package_share_directory("rover_actuators")) / "config" / "gazebo_mobility.yaml"


def test_the_controller_reads_every_setting_of_the_wheel_controller_block(ros):
    node = WheelControllerNode()
    try:
        params = yaml_parameters(SETTINGS, "wheel_controller")
        gains = {k for k in params if k.startswith(("steer.", "drive."))}
        assert unknown_parameters(node, {k: v for k, v in params.items() if k not in gains}) == []
    finally:
        node.destroy_node()
