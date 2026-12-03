"""can_hardware.launch.py hands every board node the directions.yaml of its side."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext

pytestmark = pytest.mark.unit

LAUNCH = Path(get_package_share_directory("rover_bringup")) / "launch" / "can_hardware.launch.py"


@pytest.mark.parametrize("side,other", [("actuator", "sensor"), ("sensor", "actuator")])
def test_a_board_node_gets_the_directions_of_its_side(side, other):
    spec = importlib.util.spec_from_file_location("can_hardware", LAUNCH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    context = LaunchContext()
    context.launch_configurations.update(
        topics="names",
        arm_params="settings",
        channel="",
        boards="",
        actuator_directions="actuator_file",
        sensor_directions="sensor_file",
    )
    files = launch.parameters_of(context, f"wrist_{side}", "arm_params")
    assert files == ["names", "settings", f"{side}_file"]
    assert f"{other}_file" not in files
    assert launch.parameters_of(context, "can_bus", "arm_params") == ["names", "settings"]
