"""biobox_driver matches contract.yaml and declares every key of its file."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_biobox.biobox_driver.biobox_driver_node import BioboxDriverNode
from rover_biobox.settings import NODE, PackageFiles
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_biobox"))


def build():
    return BioboxDriverNode(cli_args=PackageFiles().cli_args())


def test_every_key_of_the_parameter_file_is_declared(ros):
    node = build()
    try:
        (path,) = PackageFiles().parameters()
        assert unknown_parameters(node, yaml_parameters(path, NODE)) == []
    finally:
        node.destroy_node()


def test_the_nodes_match_their_contract(ros):
    watcher = Probe("biobox_contract_watcher")
    with ros.running(watcher, build()):
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(watcher, contract, [NODE], timeout=15) == []
