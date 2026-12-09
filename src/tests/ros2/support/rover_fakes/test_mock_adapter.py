"""The mock adapter: contract entries (by: mock), keys of mock_drive.yaml, bad values, exit."""

import signal
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rover_fakes.mock.mock_adapter_node import MockAdapterNode
from rover_msgs.msg import WheelFeedback
from rover_node_kit.node.parameters import OVERRIDABLE
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    file_overrides,
    load_contract,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_fakes"))
SETTINGS = SHARE / "config" / "mock_drive.yaml"


def mock(**values):
    return MockAdapterNode(parameter_overrides=file_overrides("mock_adapter", SETTINGS, **values))


def test_the_adapter_matches_the_contract(ros):
    watcher, node = Probe("contract_watcher"), mock()
    with ros.running(watcher, node):
        contract = load_contract(SHARE / "contract.yaml", by="all")
        own = {
            s: [e for e in contract[s] if e.get("by") == "mock"]
            for s in ("subscribes", "publishes")
        }
        assert contract_problems(watcher, own, [node.get_name()], timeout=10) == []


def test_every_key_of_the_mock_settings_is_declared(ros, monkeypatch):
    # only what the code declares counts, not every key it was given
    monkeypatch.setitem(OVERRIDABLE, "automatically_declare_parameters_from_overrides", False)
    node = mock()
    try:
        params = yaml_parameters(SHARE / "config" / "mock_drive.yaml", node.get_name())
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
        mock(**{name: value}).destroy_node()


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_adapter_stops_cleanly_even_with_a_stopped_clock(ros, sig, tmp_path):
    probe = Probe("process_watcher")
    name = f"mock_adapter_{int(sig)}"  # not a node an earlier test left in the discovery cache
    script = f"{get_package_prefix('rover_fakes')}/lib/rover_fakes/mock_adapter"
    renamed = tmp_path / "mock_drive.yaml"  # the file's block under the name of this run
    renamed.write_text(SETTINGS.read_text().replace("mock_adapter:", f"{name}:"))
    with ros.running(probe):
        extra = ("--ros-args", "--params-file", str(renamed), "-p", "use_sim_time:=true")
        extra += ("-r", f"__node:={name}")
        with NodeProcess([script, *extra]) as node:
            wait_for(lambda: name in probe.get_node_names(), 20, "mock_adapter to appear")
            settle(0.3)
            code = node.stop(sig)
    assert_clean_exit(code, node.output())


def test_an_effort_turns_that_wheel_forward(ros):
    node, probe = mock(), Probe("drive_side")
    probe.listen("mobility/wheel_feedback", WheelFeedback)
    effort = probe.create_publisher(JointState, "mobility/effort_cmd", 10)
    command = JointState(name=["fl_drive"], effort=[0.5])
    probe.create_timer(0.02, lambda: effort.publish(command))
    with ros.running(node, probe):

        def turning():
            messages = probe.messages("mobility/wheel_feedback")
            return bool(messages) and messages[-1].modules[0].drive_velocity > 1.0

        wait_for(turning, 10, "the front left wheel to turn")
        modules = probe.messages("mobility/wheel_feedback")[-1].modules
    assert [m.drive_velocity for m in modules[1:]] == [0.0] * 3
