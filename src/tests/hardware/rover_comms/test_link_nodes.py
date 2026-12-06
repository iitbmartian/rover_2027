"""The heartbeat, the watchdog and the supervisor on real topics."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from rover_comms.bridge_supervisor_node import BridgeSupervisorNode
from rover_comms.link_heartbeat_node import BEST_EFFORT, LinkHeartbeatNode
from rover_comms.link_watchdog_node import LinkWatchdogNode
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    missing_parameters,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Bool, Empty

pytestmark = pytest.mark.ros

CONTRACT = Path(get_package_share_directory("rover_comms")) / "contract.yaml"


def params(**kw):
    return [Parameter(k, value=v) for k, v in kw.items()]


def test_the_heartbeat_is_published_steadily(ros):
    probe = Probe("beat_probe")
    probe.listen("comms/heartbeat", Empty, BEST_EFFORT)
    node = LinkHeartbeatNode(parameter_overrides=params(rate=50.0))
    with ros.running(probe, node):
        wait_for(lambda: probe.count("comms/heartbeat") >= 5, 5, "heartbeats")


def watchdog(ros, **kw):
    probe = Probe("wd_probe")
    probe.listen("mobility/estop_request", Bool, 10)
    beat = probe.create_publisher(Empty, "comms/heartbeat", BEST_EFFORT)
    node = LinkWatchdogNode(parameter_overrides=params(timeout=0.3, **kw))
    return probe, beat, node


def test_silence_asks_for_a_stop_and_beats_keep_it_quiet(ros):
    probe, beat, node = watchdog(ros)
    with ros.running(probe, node):
        for _ in range(10):  # 1 s of beats, longer than the timeout
            beat.publish(Empty())
            settle(0.1)
        assert probe.count("mobility/estop_request") == 0
        wait_for(lambda: probe.count("mobility/estop_request") >= 2, 5, "a repeated stop request")
        assert all(m.data for m in probe.messages("mobility/estop_request"))


def test_a_returning_heartbeat_never_releases(ros):
    probe, beat, node = watchdog(ros)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("mobility/estop_request") >= 1, 5, "a stop request")
        for _ in range(10):
            beat.publish(Empty())
            settle(0.1)
        assert not any(not m.data for m in probe.messages("mobility/estop_request"))


def test_no_heartbeat_at_all_counts_as_silent(ros):
    probe, _, node = watchdog(ros)
    with ros.running(probe, node):
        wait_for(lambda: probe.count("mobility/estop_request") >= 1, 5, "a stop request")


@pytest.mark.parametrize("name", ["rate", "timeout"])
def test_a_non_positive_setting_is_refused(ros, name):
    node = LinkHeartbeatNode if name == "rate" else LinkWatchdogNode
    with pytest.raises((ValueError, RuntimeError)):
        node(parameter_overrides=params(**{name: 0.0}))


def test_the_supervisor_needs_a_peer_address(ros):
    with pytest.raises(ValueError):
        BridgeSupervisorNode()


def test_the_supervisor_restarts_a_stuck_bridge_once(ros, monkeypatch, tmp_path):
    marker = tmp_path / "restarted"
    monkeypatch.setattr("rover_comms.bridge_supervisor_node.ping", lambda host: True)
    node = BridgeSupervisorNode(
        parameter_overrides=params(
            peer_address="127.0.0.1",
            silent_after=0.5,
            cooldown=60.0,
            restart_command=["touch", str(marker)],
        )
    )
    with ros.running(node):
        wait_for(marker.exists, 8, "the restart command")


def test_the_supervisor_leaves_a_bridge_alone_when_the_radio_is_down(ros, monkeypatch, tmp_path):
    marker = tmp_path / "restarted"
    monkeypatch.setattr("rover_comms.bridge_supervisor_node.ping", lambda host: False)
    node = BridgeSupervisorNode(
        parameter_overrides=params(
            peer_address="127.0.0.1",
            silent_after=0.5,
            cooldown=1.0,
            restart_command=["touch", str(marker)],
        )
    )
    with ros.running(node):
        settle(2.5)
    assert not marker.exists()


@pytest.mark.parametrize(
    "group,make",
    [
        ("heartbeat", lambda: LinkHeartbeatNode()),
        ("watchdog", lambda: LinkWatchdogNode()),
        (
            "supervisor",
            lambda: BridgeSupervisorNode(parameter_overrides=params(peer_address="127.0.0.1")),
        ),
    ],
)
def test_each_node_matches_its_contract(ros, group, make):
    watcher, node = Probe("contract_watcher"), make()
    with ros.running(watcher, node):
        assert (
            contract_problems(
                watcher, load_contract(CONTRACT, by=group), [node.get_name()], timeout=5
            )
            == []
        )


@pytest.mark.parametrize(
    "name,make",
    [
        ("link_heartbeat", lambda: LinkHeartbeatNode()),
        ("link_watchdog", lambda: LinkWatchdogNode()),
        (
            "bridge_supervisor",
            lambda: BridgeSupervisorNode(parameter_overrides=params(peer_address="127.0.0.1")),
        ),
    ],
)
def test_the_parameter_file_has_no_misspelt_names_and_misses_none(ros, name, make):
    given = yaml_parameters(
        Path(get_package_share_directory("rover_comms")) / "config" / "comms.yaml", name
    )
    node = make()
    try:
        assert unknown_parameters(node, given) == []
        assert missing_parameters(node, given) == []
    finally:
        node.destroy_node()
