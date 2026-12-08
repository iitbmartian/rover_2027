"""Every name in the shared limits file is one the steering node reads."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_drive_control.settings import PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_test_utils import unknown_parameters, yaml_parameters

pytestmark = pytest.mark.ros

LIMITS = Path(get_package_share_directory("rover_description")) / "config" / "rover_limits.yaml"


def test_the_steering_node_declares_every_limit(ros):
    node = SwerveKinematicsNode(cli_args=PackageFiles().cli_args("swerve_kinematics"))
    try:
        params = yaml_parameters(LIMITS, node.get_name())
        assert len(params) == 5
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()
