"""Every wheel_controller setting of every domain is one the controller reads."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.settings import PackageFiles
from rover_drive_joints.joint_names import JOINTS
from rover_test_utils import yaml_parameters

pytestmark = pytest.mark.ros

FILES = [
    ("rover_fakes", "mock_drive.yaml"),
    ("configs", "mobility/parameters/gazebo.yaml"),
    ("configs", "mobility/parameters/hardware.yaml"),
    ("configs", "mobility/parameters/unity.yaml"),
    ("configs", "mobility/parameters/unity_effort.yaml"),
    ("configs", "mobility/parameters/unity_lockstep.yaml"),
]
GAINS = (
    "kp ki kd kv kr out_limit i_limit hold_i_limit d_filter_tau slew_rate deadzone "
    "zero_setpoint_eps"
).split()


def path(package, name):
    if package == "configs":  # a file below configs/
        return ConfigFiles().path(name)
    return Path(get_package_share_directory(package)) / "config" / name


@pytest.mark.parametrize("package,name", FILES)
def test_the_controller_reads_every_setting(ros, package, name):
    node = WheelControllerNode(cli_args=PackageFiles().cli_args("wheel_controller"))
    try:
        declared = set(node.get_parameters_by_prefix(""))
        # the shared groups, and one joint's own gains over them
        groups = ("steer", "drive", *JOINTS)
        known = declared | {f"{group}.{gain}" for group in groups for gain in GAINS}
        given = yaml_parameters(path(package, name), "wheel_controller")
        loops = ConfigFiles().path("mobility/nodes/loops.yaml")
        given.update(yaml_parameters(loops, "wheel_controller"))
        assert given
        assert [n for n in given if n not in known] == []
    finally:
        node.destroy_node()
