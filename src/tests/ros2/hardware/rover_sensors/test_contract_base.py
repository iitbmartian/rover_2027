# The base sensor against its entries (by: base) of contract.yaml.
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract

SHARE = Path(get_package_share_directory("rover_sensors"))
PROGRAM = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors" / "base_sensor_node"
pytestmark = pytest.mark.ros


def test_the_base_sensor_matches_the_contract(ros):
    contract = load_contract(SHARE / "contract.yaml", by="base")
    argv = [str(PROGRAM), "--ros-args", "--params-file", str(full(SHARE / "config" / "arm.yaml"))]
    watcher = Probe("contract_watcher")
    with ros.running(watcher), NodeProcess(argv):
        assert contract_problems(watcher, contract, ["base_sensor"], timeout=15) == []
