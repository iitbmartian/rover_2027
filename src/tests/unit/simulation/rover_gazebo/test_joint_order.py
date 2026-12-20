"""The code's joint order must be the controllers' joint order: commands are plain arrays."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

pytestmark = pytest.mark.unit

CONFIG = Path(get_package_share_directory("rover_gazebo")) / "config"
ORDER = yaml.safe_load((CONFIG / "gazebo_drive.yaml").read_text())["gazebo_adapter"][
    "ros__parameters"
]["command_order"]


@pytest.mark.parametrize(
    "controller,joints",
    [
        ("steer_pid_controller", [f"{w}_steer" for w in ORDER]),
        ("wheel_pid_controller", [f"{w}_drive" for w in ORDER]),
        ("rocker_coupling_controller", ["FLS_joint", "BLS_joint", "BRS_joint", "FRS_joint"]),
    ],
)
def test_the_order_matches_the_controller(controller, joints):
    config = yaml.safe_load((CONFIG / "controllers.yaml").read_text())
    assert config[controller]["ros__parameters"]["joints"] == joints
