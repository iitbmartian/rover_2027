"""Each node matches contract.yaml, and the files of each declare no unknown parameter."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_health.computer.computer_monitor_node import ComputerMonitorNode
from rover_health.managers.computer_health_node import ComputerHealthNode
from rover_health.managers.health_summary_node import HealthSummaryNode
from rover_health.managers.power_health_node import PowerHealthNode
from rover_health.power_box.power_box_bridge_node import PowerBoxBridgeNode
from rover_health.settings import PackageFiles
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_health"))
FILES = PackageFiles()
NODES = {
    "power_box_bridge": (
        PowerBoxBridgeNode,
        ["-p", "udp_port:=0", "-p", "bind_address:=127.0.0.1"],
    ),
    "computer_monitor": (ComputerMonitorNode, []),
    "power_health": (PowerHealthNode, []),
    "computer_health": (ComputerHealthNode, []),
    "health_summary": (HealthSummaryNode, []),
}


def make(name):
    """The node of this name, with its files as the launch gives them."""
    cls, extra = NODES[name]
    args = FILES.arguments(name)
    return cls(cli_args=[*args, *extra])


@pytest.mark.parametrize("name", NODES)
def test_a_node_matches_its_contract(ros, name):
    watcher, node = Probe("contract_watcher"), make(name)
    contract = load_contract(SHARE / "contract.yaml", by=name)
    with ros.running(watcher, node):
        assert contract_problems(watcher, contract, [node.get_name()], timeout=5) == []


@pytest.mark.parametrize("name", NODES)
def test_every_parameter_of_the_files_of_a_node_is_declared_by_it(ros, name):
    node = make(name)
    params = {}
    for path in FILES.parameters(name):
        params.update(yaml_parameters(path, name))
    try:
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()
