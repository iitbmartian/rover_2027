"""The health nodes carry the name of their computer, so three computers share one ROS domain."""

import pytest
from processes_fakes import REPO, Rig, load_processes

from app.output import DOWN, PARTLY, UP
from stack.computers import Computers
from stack.graph import Snapshot
from stack.processes import Launch
from stack.session import Session

pytestmark = pytest.mark.unit

MONITORS = ["computer_monitor_pi", "computer_monitor_jetson", "computer_monitor_nuc"]
ONCE = ["power_box_bridge", "power_health", "computer_health", "health_summary"]


def computers():
    return Computers.load(REPO / "configs/stack/computers.yaml")


def test_a_launch_names_a_node_for_each_computer_and_the_rest_once():
    launch = Launch(
        "p", "f", nodes=("a", "m_{computer}", "b"), selects=("a", "m_{computer}"), once_on="pi"
    )
    pi = launch.placed(("pi", "jetson"))
    assert pi.nodes == ("a", "m_pi", "m_jetson", "b") and pi.selects == ("a", "m_pi", "m_jetson")
    jetson = launch.placed(("jetson",))
    assert jetson.nodes == ("m_jetson",) and jetson.selects == ("m_jetson",)


def test_a_simulator_runs_every_node_on_the_one_computer():
    launch = Launch("p", "f", nodes=("a", "m_{computer}"), once_on="pi")
    assert launch.placed(("laptop",), "gazebo").nodes == ("a", "m_laptop")


def test_the_health_process_expects_a_monitor_for_each_computer_that_runs_it():
    processes = load_processes().placed(computers().runs)
    assert sorted(processes.get("health").nodes) == sorted([*ONCE, *MONITORS])


def test_each_computer_starts_only_its_own_monitor_and_the_pi_the_four_others():
    processes = load_processes()
    assert processes.placed(lambda _: ("jetson",)).get("health").nodes == (
        "computer_monitor_jetson",
    )
    assert processes.placed(lambda _: ("pi",)).get("health").nodes == (
        "power_box_bridge", "computer_monitor_pi", "power_health", "computer_health",
        "health_summary",
    )  # fmt: skip


def test_the_pi_starts_all_five_with_the_launch_argument_of_the_names(tmp_path):
    rig = Rig(tmp_path)
    assert rig.runner.up(["health"]) == 0
    (words,) = rig.world.started
    assert "computer:=pi" in words
    nodes = next(w for w in words if w.startswith("nodes:="))[7:].split(",")
    assert sorted(nodes) == sorted([*ONCE, "computer_monitor_pi"])
    assert sorted(rig.world.nodes) == sorted([*ONCE, "computer_monitor_pi"])


def test_the_jetson_starts_its_monitor_only_beside_the_nodes_of_the_pi(tmp_path):
    jetson = Rig(tmp_path, computer="jetson")
    jetson.world.nodes += [*ONCE, "computer_monitor_pi"]  # the Pi is up
    assert jetson.runner.up(["health"]) == 0
    (words,) = jetson.world.started
    assert "computer:=jetson" in words and "nodes:=computer_monitor_jetson" in words
    assert jetson.world.nodes.count("power_health") == 1  # nothing runs twice


def test_status_on_the_laptop_has_a_row_for_each_computer(tmp_path):
    rig = Rig(tmp_path)
    world = rig.world
    world.nodes += [*ONCE, "computer_monitor_pi", "computer_monitor_jetson"]
    session = Session(
        load_processes(), computers(), "laptop", "", rig.runner, None, rig.parts.graph, rig.out
    )
    health = {r.computer: r for r in session.rows() if r.name == "health"}
    assert list(health) == ["pi", "jetson", "nuc"]
    assert [health[c].state for c in health] == [UP, UP, DOWN]
    assert [n for n, _ in health["nuc"].nodes] == ["computer_monitor_nuc"]
    assert next(n for n, _ in health["pi"].nodes) == "power_box_bridge"


def test_a_pi_without_its_monitor_is_partly_up(tmp_path):
    rig = Rig(tmp_path)
    rig.world.nodes += ONCE
    session = Session(
        load_processes(), computers(), "laptop", "", rig.runner, None, rig.parts.graph, rig.out
    )
    pi = next(r for r in session.rows() if r.name == "health" and r.computer == "pi")
    assert pi.state == PARTLY and pi.detail == "computer_monitor_pi missing"


def test_the_graph_tells_two_monitors_apart():
    snapshot = Snapshot(["/computer_monitor_pi", "/computer_monitor_jetson"])
    assert snapshot.has("computer_monitor_jetson") and not snapshot.has("computer_monitor_nuc")
    assert snapshot.duplicates == ()
