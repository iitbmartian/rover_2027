"""The contract and the parameter files of the arm nodes."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_arm_control.settings import NODE_FILES, PackageFiles
from rover_msgs.msg import ArmJog
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)
from std_msgs.msg import String
from test_arm_mode import NODES, build

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_arm_control"))


@pytest.mark.parametrize("name", list(NODES))
def test_every_key_of_the_parameter_files_is_declared(ros, name):
    node = build(name)
    try:
        params = {}
        for path in PackageFiles().parameters(name):
            params.update(yaml_parameters(path, name))
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()


def test_each_node_loads_the_files_of_configs_arm():
    names = {n: [Path(p).name for p in PackageFiles().parameters(n)] for n in NODE_FILES}
    assert names == {
        "arm_mode": ["modes.yaml"],
        "arm_joint_control": ["limits.yaml", "estop_timeout.yaml", "joint.yaml"],
        "arm_ik": [],
    }


def test_names_yaml_names_every_node():
    names = yaml.safe_load((SHARE / "config" / "names.yaml").read_text())
    assert set(names) == set(NODES)


def test_a_missing_value_stops_the_node_by_name_and_file(ros):
    limits = PackageFiles().parameters("arm_joint_control")[0]
    args = ["--ros-args", "--params-file", limits, "-p", "estop_timeout:=0.0"]
    with pytest.raises(ValueError, match="update_rate is not set: pass configs/arm/nodes/joint"):
        NODES["arm_joint_control"](cli_args=args)


def test_the_nodes_match_the_contract(ros):
    watcher = Probe("watcher")
    watcher.create_publisher(String, "arm/mode", LATCHED)
    watcher.create_publisher(ArmJog, "arm/jog", 10)
    nodes = [build(name) for name in NODES]
    with ros.running(watcher, *nodes):
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(watcher, contract, list(NODES), timeout=10) == []
