"""The code's joint order must be the controllers' joint order: commands are plain arrays."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.values.wheels import WHEELS

pytestmark = pytest.mark.unit

CONFIG = Path(get_package_share_directory("rover_gazebo")) / "config"
ADAPTER = Path(get_package_share_directory("rover_actuators")) / "config"
STATIONS = dict(
    zip(WHEELS, GeometryLoader.load(GeometryLoader.default_path()).stations, strict=True)
)
ORDER = yaml.safe_load((ADAPTER / "gazebo_mobility.yaml").read_text())["gazebo_adapter"][
    "ros__parameters"
]["command_order"]


@pytest.mark.parametrize(
    "controller,joints",
    [
        ("steer_pid_controller", [STATIONS[w].steer_joint for w in ORDER]),
        ("wheel_pid_controller", [STATIONS[w].drive_joint for w in ORDER]),
        ("rocker_coupling_controller", ["FLS_joint", "BLS_joint", "BRS_joint", "FRS_joint"]),
    ],
)
def test_the_order_matches_the_controller(controller, joints):
    config = yaml.safe_load((CONFIG / "controllers.yaml").read_text())
    assert config[controller]["ros__parameters"]["joints"] == joints
