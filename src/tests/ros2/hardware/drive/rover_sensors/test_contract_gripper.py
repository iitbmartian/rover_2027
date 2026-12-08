# The gripper_sensor node against its entries of contract.yaml.
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract

SHARE = Path(get_package_share_directory("rover_sensors"))
CONTRACT = load_contract(SHARE / "contract.yaml", by="gripper")
pytestmark = pytest.mark.ros


def test_the_node_matches_the_contract(ros):
    program = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors"
    argv = [str(program / "gripper_sensor_node"), "--ros-args", "--params-file"]
    argv.append(str(full(SHARE / "config" / "arm.yaml")))
    watcher = Probe("contract_watcher")
    with ros.running(watcher), NodeProcess(argv) as process:
        problems = contract_problems(watcher, CONTRACT, ["gripper_sensor"], timeout=15)
        assert problems == [], process.output()
