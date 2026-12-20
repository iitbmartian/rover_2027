"""The mock adapter: contract entries (by: mock), keys of mock_drive.yaml, bad values, exit, and
the wheels moving by the time that passed."""

import signal
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_fakes.mock.mock_adapter_node import MAX_STEP, MockAdapterNode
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
        ("command_timeout", 0.0),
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


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def stepping(ros_node):
    ros_node.joint_pub = Sink()
    return ros_node


def effort(node, joint, value):
    names = list(JOINTS)
    values = [value if name == joint else 0.0 for name in names]
    node.on_effort(JointStateMsg.make(node.get_clock().now().to_msg(), names, effort=values))


def test_an_effort_turns_that_wheel_forward_in_the_joint_states(ros):
    node = stepping(mock())
    try:
        for _ in range(40):
            effort(node, "fl_drive", 0.5)
            settle(0.02)
            node.step()
        assert node.vel["fl_drive"] > 1.0 and node.drive_pos["fl_drive"] > 0.0
        assert [node.vel[j] for j in DRIVE_JOINTS if j != "fl_drive"] == [0.0] * 3
        assert node.joint_pub.msgs
    finally:
        node.destroy_node()


def test_a_late_step_moves_the_wheel_by_the_time_that_really_passed(ros):
    node = stepping(mock())

    def step_after(wait):
        settle(wait)
        effort(node, "fr_drive", 0.3)  # stays fresh, as the controller keeps it
        node.step()

    try:
        for _ in range(60):
            step_after(0.02)  # up to a steady speed
        before, began = node.drive_pos["fr_drive"], time.monotonic()
        for _ in range(5):
            step_after(0.05)  # more than twice as slow as update_rate asks
        moved = node.drive_pos["fr_drive"] - before
        assert moved == pytest.approx(node.vel["fr_drive"] * (time.monotonic() - began), rel=0.1)
    finally:
        node.destroy_node()


def test_a_stall_longer_than_max_step_does_not_throw_the_wheel_ahead(ros):
    node = stepping(mock())
    try:
        for _ in range(30):
            effort(node, "fr_drive", 0.3)
            settle(0.02)
            node.step()
        before, speed = node.drive_pos["fr_drive"], node.vel["fr_drive"]
        settle(MAX_STEP + 0.6)
        effort(node, "fr_drive", 0.3)
        node.step()
        assert node.drive_pos["fr_drive"] - before <= speed * MAX_STEP * 1.5 + 0.1
    finally:
        node.destroy_node()
