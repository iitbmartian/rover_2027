"""The estop node owns mobility/estop and works with no teleop running."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from rover_drive_control.estop_node import EstopNode
from rover_node_kit.qos import LATCHED
from rover_node_kit.topics import STATE_SUB
from rover_test_utils import Probe, load_contract, settle, wait_for
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_drive_control"))


def setup(ros, **params):
    probe = Probe("estop_probe")
    probe.listen("mobility/estop", Bool, STATE_SUB)
    request = probe.create_publisher(Bool, "mobility/estop_request", 10)
    node = EstopNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    return probe, request, node


def last(probe):
    return probe.messages("mobility/estop")[-1].data


def test_it_starts_engaged_and_only_a_request_releases(ros):
    probe, request, node = setup(ros, publish_rate=20.0)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("mobility/estop") >= 5, 5, "a steady state")
        assert all(m.data for m in probe.messages("mobility/estop"))
        request.publish(Bool(data=False))
        wait_for(lambda: not last(probe), 5, "the release")


def test_it_publishes_on_wall_time_while_a_simulator_is_paused(ros):
    probe, _, node = setup(ros, publish_rate=20.0, use_sim_time=True)  # and no /clock
    with ros.running(probe, node):
        wait_for(lambda: probe.count("mobility/estop") >= 5, 5, "a steady state")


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


def test_it_can_start_stopped(ros):
    probe, _, node = setup(ros, start_stopped=True)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("mobility/estop") and last(probe), 5, "the stop")


def test_a_late_node_is_told_the_state_by_the_latched_topic(ros):
    probe, request, node = setup(ros)
    late = Probe("late_node")
    late.listen("mobility/estop", Bool, LATCHED)
    with ros.running(probe, node):
        settle(0.5)
        request.publish(Bool(data=True))
        wait_for(lambda: last(probe), 5, "the stop")
        with ros.running(late):
            wait_for(lambda: late.count("mobility/estop"), 5, "the state")
            assert late.messages("mobility/estop")[-1].data


def test_the_node_matches_its_contract(ros):
    from rover_test_utils import contract_problems

    probe, request, node = setup(ros)
    with ros.running(probe, node):
        contract = load_contract(SHARE / "contract.yaml", by="estop")
        assert contract_problems(probe, contract, [node.get_name()], timeout=10) == []
