"""The blocks of the Gazebo settings files, the v8.2 rover's among them."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.model.model_joints_node import ModelJointsNode
from rover_drive_control.settings import PackageFiles
from rover_test_utils import unknown_parameters, yaml_parameters

pytestmark = pytest.mark.ros

CONFIG = Path(get_package_share_directory("rover_gazebo")) / "config"
SETTINGS = CONFIG / "gazebo_drive.yaml"


def test_the_controller_reads_every_setting_of_the_wheel_controller_block(ros):
    node = WheelControllerNode(cli_args=PackageFiles().cli_args("wheel_controller"))
    try:
        params = yaml_parameters(SETTINGS, "wheel_controller")
        gains = {k for k in params if k.startswith(("steer.", "drive."))}
        assert unknown_parameters(node, {k: v for k, v in params.items() if k not in gains}) == []
    finally:
        node.destroy_node()


def test_the_v82_gains_name_every_gain_of_the_old_rover_and_nothing_new(ros):
    old = yaml_parameters(SETTINGS, "wheel_controller")
    new = yaml_parameters(CONFIG / "gazebo_drive_v82.yaml", "wheel_controller")
    assert set(new) == {k for k in old if k.startswith(("steer.", "drive."))}
    node = ModelJointsNode(cli_args=PackageFiles().cli_args("model_joints"))
    try:
        params = yaml_parameters(CONFIG / "gazebo_drive_v82.yaml", "model_joints")
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()


def test_the_v82_suspension_is_held_at_the_zero_pose_with_gains_the_hold_reads():
    block = yaml.safe_load((CONFIG / "controllers_v82.yaml").read_text())
    held = block["rocker_coupling_controller"]["ros__parameters"]
    source = yaml.safe_load((CONFIG / "controllers.yaml").read_text())
    assert set(held) <= set(source["rocker_coupling_controller"]["ros__parameters"])
    assert held["capture_rest"] is False
