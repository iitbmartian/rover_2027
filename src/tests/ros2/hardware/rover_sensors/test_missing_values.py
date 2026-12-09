"""A board node started with its settings file alone, without the values configs/ gives it, stops
and names a parameter: no CAN value is written in the node as a fallback."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rover_test_utils import NodeProcess

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_sensors"))
PROGRAMS = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors"
# executable, settings file, the first parameter the node reads from configs/. The ODrive node
# reads heartbeat.type against the largest type, which id_shift gives, so id_shift comes first.
CASES = [
    ("wheel_sensor_node", "wheels.yaml", "class"),
    ("wrist_sensor_node", "arm.yaml", "class"),
    ("base_sensor_node", "arm.yaml", "class"),
    ("gripper_sensor_node", "arm.yaml", "class"),
    ("odrive_sensor_node", "arm.yaml", "id_shift"),
]


@pytest.mark.limit(30)
@pytest.mark.parametrize("executable,settings,name", CASES)
def test_a_node_without_its_configs_values_stops_and_names_one(executable, settings, name):
    file = SHARE / "config" / settings
    argv = [str(PROGRAMS / executable), "--ros-args", "--params-file", str(file)]
    with NodeProcess(argv) as node:
        assert node.wait_exit(15.0) not in (None, 0), node.output()
        assert f"parameter {name} is unset" in node.output(), node.output()
