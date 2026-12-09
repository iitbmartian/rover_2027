"""Every name in the shared limits file is one the steering node reads."""

import pytest
from rover_configs import ConfigFiles
from rover_drive_control.settings import PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_test_utils import unknown_parameters, yaml_parameters

pytestmark = pytest.mark.ros

LIMITS = ConfigFiles().path("mobility/limits.yaml")


def test_the_steering_node_declares_every_limit(ros):
    node = SwerveKinematicsNode(cli_args=PackageFiles().cli_args("swerve_kinematics"))
    try:
        params = yaml_parameters(LIMITS, node.get_name())
        assert len(params) == 5
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()
