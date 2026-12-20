"""The Unity adapter matches its contract entries (by: unity), and reads all its settings, and the
controller reads those of the Unity parameters files."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.settings import PackageFiles
from rover_node_kit.node.parameters import OVERRIDABLE
from rover_test_utils import (
    Probe,
    contract_problems,
    file_overrides,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)
from rover_unity.drive.unity_drive_node import UnityDriveNode

pytestmark = pytest.mark.ros

SIDES = ("subscribes", "publishes")

SHARE = Path(get_package_share_directory("rover_unity"))
SETTINGS = SHARE / "config" / "unity_drive.yaml"
# the controls' values of Unity: setpoint mode, and the two modes with the loops here
PARAMETERS = ["unity", "unity_effort", "unity_lockstep"]


def test_the_adapter_matches_the_contract(ros):
    watcher = Probe("contract_watcher")
    node = UnityDriveNode(parameter_overrides=file_overrides("unity_adapter", SETTINGS))
    with ros.running(watcher, node):
        contract = load_contract(SHARE / "contract.yaml", by="all")
        own = {s: [e for e in contract[s] if e.get("by") == "unity"] for s in SIDES}
        assert contract_problems(watcher, own, [node.get_name()], timeout=10) == []


def test_every_key_of_the_adapter_settings_is_declared(ros, monkeypatch):
    # only what the code declares counts, not every key it was given
    monkeypatch.setitem(OVERRIDABLE, "automatically_declare_parameters_from_overrides", False)
    node = UnityDriveNode(parameter_overrides=file_overrides("unity_adapter", SETTINGS))
    try:
        params = yaml_parameters(SETTINGS, "unity_adapter")
        assert params
        assert unknown_parameters(node, params) == []
        # the node holds what the file says
        for name, value in params.items():
            assert node.get_parameter(name).value == value, name
    finally:
        node.destroy_node()


@pytest.mark.parametrize("name", PARAMETERS)
def test_the_controller_reads_every_setting_of_the_wheel_controller_block(ros, name):
    node = WheelControllerNode(cli_args=PackageFiles().cli_args("wheel_controller"))
    try:
        path = ConfigFiles().path(f"mobility/parameters/{name}.yaml")
        params = yaml_parameters(path, "wheel_controller")
        assert params
        gains = {k for k in params if k.startswith(("steer.", "drive."))}
        assert unknown_parameters(node, {k: v for k, v in params.items() if k not in gains}) == []
    finally:
        node.destroy_node()
