"""The mock adapter: its contract entries (by: mock), the keys of mock.yaml, bad values, exit."""

import signal
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.parameter import Parameter
from rover_actuators.mock_adapter_node import MockAdapterNode
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    load_contract,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_actuators"))


def test_the_adapter_matches_the_contract(ros):
    watcher, node = Probe("contract_watcher"), MockAdapterNode()
    with ros.running(watcher, node):
        contract = load_contract(SHARE / "contract.yaml", by="all")
        own = {
            s: [e for e in contract[s] if e.get("by") == "mock"]
            for s in ("subscribes", "publishes")
        }
        assert contract_problems(watcher, own, [node.get_name()], timeout=10) == []


def test_every_key_of_the_mock_settings_is_declared(ros):
    node = MockAdapterNode()
    try:
        params = yaml_parameters(SHARE / "config" / "mock.yaml", node.get_name())
        motors = ("v_bus", "gear_ratio", "kt", "ke", "resistance", "efficiency", "max_torque")
        known = {f"{m}_motor.{f}" for m in ("steer", "drive") for f in motors}
        known |= {
            f"{p}_plant.{f}" for p in ("steer", "drive") for f in ("inertia", "viscous", "coulomb")
        }
        assert params
        assert [n for n in unknown_parameters(node, params) if n not in known] == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "name,value",
    [
        ("substeps", 0),
        ("update_rate", 0.0),
        ("drive_motor.resistance", 0.0),
        ("steer_plant.inertia", 0.0),
    ],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    with pytest.raises(ValueError, match=name.replace(".", "\\.")):
        MockAdapterNode(parameter_overrides=[Parameter(name, value=value)]).destroy_node()


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_adapter_stops_cleanly_even_with_a_stopped_clock(ros, sig):
    probe = Probe("process_watcher")
    name = f"mock_adapter_{int(sig)}"  # not a node an earlier test left in the discovery cache
    script = f"{get_package_prefix('rover_actuators')}/lib/rover_actuators/mock_adapter"
    with ros.running(probe):
        extra = ("--ros-args", "-p", "use_sim_time:=true", "-r", f"__node:={name}")
        with NodeProcess([script, *extra]) as node:
            wait_for(lambda: name in probe.get_node_names(), 20, "mock_adapter to appear")
            settle(0.3)
            code = node.stop(sig)
    assert_clean_exit(code, node.output())
