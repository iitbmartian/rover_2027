"""The estop node owns safety/estop and works with no teleop running."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from rover_safety.estop.estop_node import EstopNode
from rover_test_utils import (
    Probe,
    load_contract,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_safety"))
FILE_ARGS = ["--ros-args", "--params-file", str(SHARE / "config" / "estop.yaml")]


def estop(**params):
    """The node with its file, as the launch starts it, and some values of its own."""
    return EstopNode(
        cli_args=FILE_ARGS, parameter_overrides=[Parameter(k, value=v) for k, v in params.items()]
    )


class Request:
    """Calls the e-stop service from a probe and returns the answer."""

    def __init__(self, probe, service="safety/estop_request"):
        self.probe, self.service = probe, service

    def __call__(self, stop):
        return self.probe.call(SetBool, self.service, SetBool.Request(data=stop))


def setup(ros, **params):
    probe = Probe("estop_probe")
    probe.listen("safety/estop", Bool, STATE_SUB)
    return probe, Request(probe), estop(**params)


def last(probe):
    return probe.messages("safety/estop")[-1].data


def test_it_starts_released_and_only_a_request_stops(ros):
    probe, request, node = setup(ros, publish_rate=20.0)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("safety/estop") >= 5, 5, "a steady state")
        assert not any(m.data for m in probe.messages("safety/estop"))
        assert request(True).success
        wait_for(lambda: last(probe), 5, "the stop")


def test_it_starts_stopped_when_told_and_only_a_request_releases(ros):
    probe, request, node = setup(ros, publish_rate=20.0, start_stopped=True)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("safety/estop") >= 5, 5, "a steady state")
        assert all(m.data for m in probe.messages("safety/estop"))
        assert request(False).success
        wait_for(lambda: not last(probe), 5, "the release")


def test_it_publishes_on_wall_time_while_a_simulator_is_paused(ros):
    probe, _, node = setup(ros, publish_rate=20.0, use_sim_time=True)  # and no /clock
    with ros.running(probe, node):
        wait_for(lambda: probe.count("safety/estop") >= 5, 5, "a steady state")


def test_a_stop_request_stops(ros):
    probe, request, node = setup(ros)
    with ros.running(probe, node):
        settle(0.5)
        request(True)
        wait_for(lambda: last(probe), 5, "the stop")


def test_a_release_needs_a_request_after_the_holdoff(ros):
    probe, request, node = setup(ros, holdoff=0.3, publish_rate=20.0)
    with ros.running(probe, node):
        settle(0.5)
        request(True)
        wait_for(lambda: last(probe), 5, "the stop")
        request(False)  # right after: held key
        settle(0.2)
        assert last(probe)
        settle(0.5)
        assert last(probe), "nothing releases it by itself"
        request(False)
        wait_for(lambda: not last(probe), 5, "the release")


def test_a_stop_is_answered_ok(ros):
    probe, request, node = setup(ros)
    with ros.running(probe, node):
        answer = request(True)
        assert answer.success and answer.message == "stopped"


def test_an_early_release_is_refused_with_the_reason(ros):
    probe, request, node = setup(ros, holdoff=0.5, publish_rate=20.0)
    with ros.running(probe, node):
        settle(0.5)
        request(True)
        answer = request(False)
        assert not answer.success
        assert answer.message == "refused: released less than holdoff after the last request"
        wait_for(lambda: probe.count("safety/estop") >= 5, 5, "a steady state")
        assert last(probe), "a refused release leaves the stop on"


def test_a_release_after_the_holdoff_is_answered_ok(ros):
    probe, request, node = setup(ros, holdoff=0.3, publish_rate=20.0)
    with ros.running(probe, node):
        request(True)
        settle(0.5)
        answer = request(False)
        assert answer.success and answer.message == "released"
        wait_for(lambda: not last(probe), 5, "the release")


def test_the_held_stop_is_republished_after_a_refused_release(ros):
    probe, request, node = setup(ros, holdoff=1.0, publish_rate=20.0)
    with ros.running(probe, node):
        request(True)
        request(False)
        before = probe.count("safety/estop")
        wait_for(lambda: probe.count("safety/estop") >= before + 5, 5, "the republished state")
        assert all(m.data for m in probe.messages("safety/estop")[before:])


def test_a_late_node_is_told_the_state_by_the_latched_topic(ros):
    probe, request, node = setup(ros)
    late = Probe("late_node")  # starts released, so the stop below is the news
    late.listen("safety/estop", Bool, LATCHED)
    with ros.running(probe, node):
        settle(0.5)
        request(True)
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
    node = estop()
    try:
        params = yaml_parameters(SHARE / "config" / "estop.yaml", "estop")
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize("name", ["holdoff", "publish_rate", "start_stopped"])
def test_a_node_without_its_file_stops_and_names_the_missing_value(ros, name):
    given = yaml_parameters(SHARE / "config" / "estop.yaml", "estop")
    given.pop(name)
    overrides = [Parameter(k, value=v) for k, v in given.items()]
    with pytest.raises(ValueError, match=f"parameter {name} is not set.*estop.yaml"):
        EstopNode(parameter_overrides=overrides)


def test_the_names_come_from_parameters(ros):
    probe = Probe("renamed_probe")
    probe.listen("safety/renamed_state", Bool, STATE_SUB)
    request = Request(probe, "safety/renamed_request")
    names = {"estop_topic": "safety/renamed_state", "request_service": "safety/renamed_request"}
    node = estop(**names)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("safety/renamed_state"), 5, "the state")
        request(True)
        wait_for(lambda: probe.messages("safety/renamed_state")[-1].data, 5, "the stop")
