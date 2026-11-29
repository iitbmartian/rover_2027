"""The code's joint order must be the controllers' joint order: commands are plain arrays."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_gazebo.explicit_pid import STEER_JOINTS, WHEEL_JOINTS
from rover_gazebo.suspension import JOINTS

pytestmark = pytest.mark.unit

CONTROLLERS = Path(get_package_share_directory("rover_gazebo")) / "config" / "controllers.yaml"


@pytest.mark.parametrize(
    "controller,joints",
    [
        ("steer_controller", STEER_JOINTS),
        ("steer_pid_controller", STEER_JOINTS),
        ("wheel_controller", WHEEL_JOINTS),
        ("wheel_pid_controller", WHEEL_JOINTS),
        ("rocker_coupling_controller", JOINTS),
    ],
)
def test_the_order_matches_the_controller(controller, joints):
    config = yaml.safe_load(CONTROLLERS.read_text())
    assert tuple(config[controller]["ros__parameters"]["joints"]) == joints
