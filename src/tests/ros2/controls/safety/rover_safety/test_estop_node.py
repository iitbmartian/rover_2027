"""The estop node owns safety/estop and works with no teleop running."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from rover_safety.estop.estop_node import EstopNode
from rover_test_utils import (
    Probe,
    changed_defaults,
    load_contract,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_safety"))


def setup(ros, **params):
    probe = Probe("estop_probe")
    probe.listen("safety/estop", Bool, STATE_SUB)
    request = probe.create_publisher(Bool, "safety/estop_request", 10)
    node = EstopNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    return probe, request, node


def last(probe):
    return probe.messages("safety/estop")[-1].data


def test_it_starts_engaged_and_only_a_request_releases(ros):
    probe, request, node = setup(ros, publish_rate=20.0)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("safety/estop") >= 5, 5, "a steady state")
        assert all(m.data for m in probe.messages("safety/estop"))
        request.publish(Bool(data=False))
        wait_for(lambda: not last(probe), 5, "the release")


def test_it_publishes_on_wall_time_while_a_simulator_is_paused(ros):
    probe, _, node = setup(ros, publish_rate=20.0, use_sim_time=True)  # and no /clock
    with ros.running(probe, node):
        wait_for(lambda: probe.count("safety/estop") >= 5, 5, "a steady state")


def test_a_stop_request_stops(ros):
    probe, request, node = setup(ros)
    with ros.running(probe, node):
        settle(0.5)
        request.publish(Bool(data=True))
        wait_for(lambda: last(probe), 5, "the stop")


def test_a_release_needs_a_request_after_the_holdoff(ros):
    probe, request, node = setup(ros, holdoff=0.3, publish_rate=20.0)
    with ros.running(probe, node):
        settle(0.5)
        request.publish(Bool(data=True))
        wait_for(lambda: last(probe), 5, "the stop")
        request.publish(Bool(data=False))  # right after: held key
        settle(0.2)
        assert last(probe)
        settle(0.5)
        assert last(probe), "nothing releases it by itself"
        request.publish(Bool(data=False))
        wait_for(lambda: not last(probe), 5, "the release")


def test_it_can_start_released(ros):
    probe, _, node = setup(ros, start_stopped=False)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("safety/estop"), 5, "the state")
        assert not last(probe), "the default is stopped, so this is the opposite"


def test_a_late_node_is_told_the_state_by_the_latched_topic(ros):
    probe, request, node = setup(ros)
    late = Probe("late_node")
    late.listen("safety/estop", Bool, LATCHED)
    with ros.running(probe, node):
        settle(0.5)
        request.publish(Bool(data=True))
        wait_for(lambda: last(probe), 5, "the stop")
        with ros.running(late):
            wait_for(lambda: late.count("safety/estop"), 5, "the state")
            assert late.messages("safety/estop")[-1].data


def test_the_node_matches_its_contract(ros):
    from rover_test_utils import contract_problems

    probe, request, node = setup(ros)
    with ros.running(probe, node):
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(probe, contract, [node.get_name()], timeout=10) == []


def test_every_key_of_the_parameter_file_is_declared(ros):
    node = EstopNode()
    try:
        params = yaml_parameters(SHARE / "config" / "estop.yaml", "estop")
        assert unknown_parameters(node, params) == []
        assert changed_defaults(node, params) == {}
    finally:
        node.destroy_node()


def test_the_names_come_from_parameters(ros):
    probe = Probe("renamed_probe")
    probe.listen("safety/renamed_state", Bool, STATE_SUB)
    request = probe.create_publisher(Bool, "safety/renamed_request", 10)
    names = {"estop_topic": "safety/renamed_state", "request_topic": "safety/renamed_request"}
    node = EstopNode(parameter_overrides=[Parameter(k, value=v) for k, v in names.items()])
    with ros.running(probe, node):
        wait_for(lambda: probe.count("safety/renamed_state"), 5, "the state")
        request.publish(Bool(data=False))
        wait_for(lambda: not probe.messages("safety/renamed_state")[-1].data, 5, "the release")
