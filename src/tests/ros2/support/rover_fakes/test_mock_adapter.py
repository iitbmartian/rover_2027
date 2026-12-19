"""The mock wheel board emulator: contract entries (by: mock), keys of mock_drive.yaml, bad values,
exit, board states from the motor model and the 200 ms timeout."""

import math
import signal
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from emulator_side import EmulatorSide
from rover_fakes.mock.mock_adapter_node import MockAdapterNode
from rover_msgs.msg import Stm32BoardCommand
from rover_node_kit.node.parameters import OVERRIDABLE
from rover_node_kit.values.wheels import WHEELS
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


def speed(states, over=5):
    """rad/s of the drive over the last `over` states, from the counts; 0 with fewer states."""
    if len(states) <= over:
        return 0.0
    first, last = states[-over - 1].motor2, states[-1].motor2
    seconds = (last.stamp.sec - first.stamp.sec) + (last.stamp.nanosec - first.stamp.nanosec) * 1e-9
    counts = (last.encoder - first.encoder + 32768) % 65536 - 32768
    return counts / 10562 * 2.0 * math.pi / seconds if seconds > 0 else 0.0


def test_a_drive_duty_turns_that_wheel_forward_in_its_board_state(ros):
    node, side = mock(), EmulatorSide("drive_side")
    with ros.running(node, side.probe):
        wait_for(side.peers, 10, "the mock adapter")
        side.probe.create_timer(0.02, lambda: side.send(steer=0.0, drive=0.5, wheels=("fl",)))

        def turning():
            states = side.states("fl")
            return speed(states) > 1.0

        wait_for(turning, 10, "the front left wheel to turn")
        others = [side.states(w)[-1].motor2.encoder for w in WHEELS[1:]]
    assert others == [0.0] * 3


def test_the_boards_report_ready_and_publish_four_states_per_tick(ros):
    node, side = mock(), EmulatorSide("board_side")
    with ros.running(node, side.probe):
        wait_for(lambda: side.all_states() and all(side.health(w) for w in WHEELS), 10, "states")
        counts = [len(side.states(w)) for w in WHEELS]
        stamps = [side.states(w)[-1].motor1.stamp for w in WHEELS]
    assert max(counts) - min(counts) <= 2
    assert all(side.health(w)[-1].ready for w in WHEELS)
    assert len({(s.sec, s.nanosec) for s in stamps}) <= 2


def test_a_command_older_than_the_timeout_stops_the_wheel(ros):
    node, side = mock(command_timeout=0.2), EmulatorSide("timeout_side")
    with ros.running(node, side.probe):
        wait_for(side.peers, 10, "the mock adapter")
        timer = side.keep_commanding(drive=0.8)
        wait_for(lambda: speed(side.states("fl")) > 1.0, 10, "turn")
        side.probe.destroy_timer(timer)
        peak = speed(side.states("fl"))
        # the duty counts as zero 0.2 s after the last command, so the wheel slows down
        wait_for(lambda: speed(side.states("fl")) < 0.9 * peak, 10, "slowing down")


def test_a_late_step_moves_the_counts_by_the_time_that_really_passed(ros):
    node = mock()
    command = Stm32BoardCommand()
    command.motor2.duty = 0.3

    def step_after(wait):
        settle(wait)
        node._take_command(command, "fr")  # stays fresh, as the controller keeps it
        node.step()

    try:
        for _ in range(60):
            step_after(0.02)  # up to a steady speed
        before, began = node.drive_pos["fr_drive"], time.monotonic()
        for _ in range(5):
            step_after(0.05)  # ten times slower than update_rate asks
        moved = node.drive_pos["fr_drive"] - before
        assert moved == pytest.approx(node.vel["fr_drive"] * (time.monotonic() - began), rel=0.1)
    finally:
        node.destroy_node()
