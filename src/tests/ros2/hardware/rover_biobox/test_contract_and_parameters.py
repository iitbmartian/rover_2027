"""The six biobox nodes together match contract.yaml, and declare every key of their files."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_biobox.assay.assay_model_node import AssayModelNode
from rover_biobox.assay_supervisor.supervisor_node import AssaySupervisorNode
from rover_biobox.biobox_driver.biobox_driver_node import BioboxDriverNode
from rover_biobox.box_supervisor.box_supervisor_node import BoxSupervisorNode
from rover_biobox.panorama.panorama_stitcher_node import PanoramaStitcherNode
from rover_biobox.panorama_supervisor.supervisor_node import PanoramaSupervisorNode
from rover_biobox.settings import NODES, PackageFiles
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_biobox"))
CLASSES = {
    "biobox_driver": BioboxDriverNode,
    "box_supervisor": BoxSupervisorNode,
    "assay_supervisor": AssaySupervisorNode,
    "assay_model": AssayModelNode,
    "panorama_supervisor": PanoramaSupervisorNode,
    "panorama_stitcher": PanoramaStitcherNode,
}


def build(name):
    return CLASSES[name](cli_args=PackageFiles().cli_args(name))


def test_every_node_has_a_class():
    assert set(CLASSES) == set(NODES)


@pytest.mark.parametrize("name", NODES)
def test_every_key_of_the_parameter_file_is_declared(ros, name):
    node = build(name)
    try:
        (path,) = PackageFiles().parameters(name)
        assert unknown_parameters(node, yaml_parameters(path, name)) == []
    finally:
        node.destroy_node()


def test_the_nodes_match_their_contract(ros):
    nodes = [build(name) for name in NODES]
    watcher = Probe("biobox_contract_watcher")
    with ros.running(watcher, *nodes):
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(watcher, contract, list(NODES), timeout=15) == []
