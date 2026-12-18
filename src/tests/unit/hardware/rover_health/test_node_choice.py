"""NodeChoice: the nodes the launch file starts on each computer."""

import pytest
from rover_health.node_choice import HUB, MONITOR, NODES, NodeChoice

pytestmark = pytest.mark.unit


def test_the_pi_runs_all_four_nodes_by_default():
    assert HUB == "pi"
    assert NodeChoice("pi").nodes("") == NODES
    assert len(NODES) == 4


@pytest.mark.parametrize("computer", ["jetson", "nuc"])
def test_another_computer_runs_only_its_monitor_by_default(computer):
    assert NodeChoice(computer).nodes("") == (MONITOR,)
    assert NodeChoice(computer).nodes(f" {MONITOR} ") == (MONITOR,)


def test_the_pi_runs_the_nodes_it_is_asked_for_in_that_order():
    wanted = "computer_health, power_box_bridge"
    assert NodeChoice("pi").nodes(wanted) == ("computer_health", "power_box_bridge")


@pytest.mark.parametrize("name", ["power_box_bridge", "power_health", "computer_health"])
def test_another_computer_refuses_every_node_but_its_monitor(name):
    with pytest.raises(RuntimeError, match=f"runs only {MONITOR}.*run on pi"):
        NodeChoice("jetson").nodes(f"{MONITOR},{name}")


def test_a_name_that_is_no_health_node_is_refused_on_every_computer():
    for computer in ("pi", "jetson"):
        with pytest.raises(RuntimeError, match="unknown nodes"):
            NodeChoice(computer).nodes("nope")


def test_the_monitor_is_named_after_its_computer_and_may_be_asked_for_by_that_name():
    jetson = NodeChoice("jetson")
    assert jetson.graph_name("computer_monitor") == "computer_monitor_jetson"
    assert jetson.graph_name("power_health") == "power_health"
    assert jetson.nodes("computer_monitor_jetson") == ("computer_monitor",)
    with pytest.raises(RuntimeError):
        jetson.nodes("computer_monitor_nuc")
