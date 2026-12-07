"""Startup and wiring rules of GraphProbe, on faked graph data."""

import copy

import pytest

pytest.importorskip("rclpy")
from rover_test_utils.system.expectations import Expectations  # noqa: E402
from rover_test_utils.system.graph_probe import Interface, Wiring  # noqa: E402
from system_data import DATA, endpoint, snapshot  # noqa: E402

pytestmark = pytest.mark.unit

HEARS = endpoint(node="hearer", side="subscribers")


def problems(graph, data=DATA):
    wiring = Wiring(Expectations.from_dict(data), graph)
    return "\n".join(wiring.node_problems() + wiring.problems())


def test_the_expected_graph_has_no_problem():
    assert problems(snapshot()) == ""


def test_a_missing_node_is_reported():
    assert "hearer: not in the graph" in problems(snapshot(nodes=["talker"]))


def test_an_unexpected_node_and_a_name_used_twice_are_reported():
    found = problems(snapshot(nodes=["talker", "talker", "hearer", "stray"]))
    assert "stray: not expected" in found
    assert "talker: 2 nodes with this name" in found


def test_a_renamed_topic_is_missing_and_unexpected():
    found = problems(snapshot(endpoints=[endpoint(topic="/chatt"), HEARS]))
    assert "/chat: talker does not publish it" in found
    assert "/chatt: talker publishes it, not expected" in found
    assert "/chat: hearer subscribes and nothing publishes" in found


def test_a_wrong_type_is_reported():
    found = problems(snapshot(endpoints=[endpoint(kind="std_msgs/msg/Bool"), HEARS]))
    assert "type" in found


def test_a_wrong_qos_that_cannot_connect_is_reported():
    latched = endpoint(node="hearer", side="subscribers", qos="reliable, transient local")
    found = problems(snapshot(endpoints=[endpoint(), latched]))
    assert "qos" in found
    assert "talker cannot reach hearer" in found


def test_a_declared_outside_input_needs_no_publisher():
    data = copy.deepcopy(DATA)
    data["topics"][0]["publishers"] = {}
    data["outside_inputs"] = {"/chat": "the operator"}
    assert problems(snapshot(endpoints=[HEARS]), data) == ""


def test_an_outside_input_that_the_stack_publishes_is_stale():
    data = copy.deepcopy(DATA)
    data["outside_inputs"] = {"/chat": "the operator"}
    assert "outside_inputs" in problems(snapshot(), data)


def test_a_missing_server_is_reported():
    assert "/reset: talker serves no service" in problems(snapshot(interfaces=[]))


def test_a_client_without_a_server_is_reported():
    client = Interface("action", "client", "/go", "hearer", "t/action/Go")
    server = Interface("service", "server", "/reset", "talker", "t/srv/Reset")
    found = problems(snapshot(interfaces=[server, client]))
    assert "/go: hearer calls an action that nothing serves" in found
