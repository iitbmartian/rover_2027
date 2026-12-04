# wheel_sensor against contract.yaml (the entries marked by: wheel).
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract
from test_wheel_sensor import argv

SHARE = Path(get_package_share_directory("rover_sensors"))
pytestmark = pytest.mark.ros


@pytest.mark.limit(30)
def test_wheel_sensor_matches_the_contract(ros):
    contract = load_contract(SHARE / "contract.yaml", by="wheel")
    watcher = Probe("contract_watcher")
    with ros.running(watcher), NodeProcess(argv()):
        assert contract_problems(watcher, contract, ["wheel_sensor"], timeout=15) == []
