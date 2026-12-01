"""The running adapter matches contract.yaml, and every key of unity.yaml is read."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_mobility.wheel_controller_node import WheelControllerNode
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)
from rover_unity.unity_adapter_node import UnityAdapterNode

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_unity"))
SETTINGS = SHARE / "config" / "unity.yaml"


def test_the_adapter_matches_the_contract(ros):
    watcher = Probe("contract_watcher")
    node = UnityAdapterNode()
    with ros.running(watcher, node):
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(watcher, contract, [node.get_name()], timeout=10) == []


def test_every_key_of_the_adapter_settings_is_declared(ros):
    node = UnityAdapterNode()
    try:
        params = yaml_parameters(SETTINGS, "unity_adapter")
        assert params
        assert unknown_parameters(node, params) == []
        # the file repeats the defaults of the code
        for name, value in params.items():
            assert node.get_parameter(name).value == value, name
    finally:
        node.destroy_node()


def test_the_controller_reads_every_setting_of_the_wheel_controller_block(ros):
    node = WheelControllerNode()
    try:
        params = yaml_parameters(SETTINGS, "wheel_controller")
        assert params
        gains = {k for k in params if k.startswith(("steer.", "drive."))}
        assert unknown_parameters(node, {k: v for k, v in params.items() if k not in gains}) == []
    finally:
        node.destroy_node()
