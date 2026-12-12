"""The heartbeat, the watchdog, the supervisor, the probe and the echo on real topics."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_comms.bridge.bridge_supervisor_node import BridgeSupervisorNode
from rover_comms.heartbeat.link_heartbeat_node import LinkHeartbeatNode
from rover_comms.heartbeat.link_watchdog_node import LinkWatchdogNode
from rover_comms.probe.link_echo_node import LinkEchoNode
from rover_comms.probe.link_probe_node import LinkProbeNode
from rover_comms.topics import HEARTBEAT_QOS, PROBE_QOS
from rover_msgs.msg import LinkProbe, LinkStats
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import (
    Probe,
    contract_problems,
    file_overrides,
    load_contract,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Bool, Empty
from std_srvs.srv import SetBool

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_comms"))
CONTRACT = SHARE / "contract.yaml"
FILE = SHARE / "config" / "comms.yaml"


def make(node_class, name, commands=None, **values):
    if node_class is BridgeSupervisorNode:
        values = {"peer_address": "127.0.0.1", **values}
        return node_class(
            commands=commands, parameter_overrides=file_overrides(name, FILE, **values)
        )
    return node_class(parameter_overrides=file_overrides(name, FILE, **values))


def heartbeat(**kw):
    return make(LinkHeartbeatNode, "link_heartbeat", **kw)


def watchdog(**kw):
    return make(LinkWatchdogNode, "link_watchdog", **{"timeout": 0.3, **kw})


def supervisor(commands=None, **kw):
    return make(BridgeSupervisorNode, "bridge_supervisor", commands=commands, **kw)


def prober(**kw):
    return make(LinkProbeNode, "link_probe", **{"rate": 20.0, **kw})


class Brake:
    """A fake brake node: serves safety/brake_request and publishes safety/brake."""

    def __init__(self, serve=True):
        self.probe = Probe("fake_brake")
        self.requests = []
        self.state = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        self.beat = self.probe.create_publisher(Empty, "comms/heartbeat", HEARTBEAT_QOS)
        if serve:
            self.serve()

    def serve(self):
        def answer(request, response):
            self.requests.append(request.data)
            self.state.publish(Bool(data=request.data))
            response.success = True
            return response

        self.probe.create_service(SetBool, "safety/brake_request", answer)

    def beats(self, seconds):
        for _ in range(int(seconds / 0.1)):
            self.beat.publish(Empty())
            settle(0.1)


def test_the_heartbeat_is_published_steadily(ros):
    probe = Probe("beat_probe")
    probe.listen("comms/heartbeat", Empty, HEARTBEAT_QOS)
    with ros.running(probe, heartbeat(rate=50.0)):
        wait_for(lambda: probe.count("comms/heartbeat") >= 5, 5, "heartbeats")


def test_beats_keep_the_watchdog_quiet_and_silence_asks_for_one_stop(ros):
    brake = Brake()
    with ros.running(brake.probe, watchdog()):
        brake.beats(1.0)  # longer than the timeout
        assert brake.requests == []
        wait_for(lambda: brake.requests, 5, "a stop request")
        settle(0.6)
        assert brake.requests == [True]  # once: safety/brake shows the stop


def test_a_returning_heartbeat_never_releases(ros):
    brake = Brake()
    with ros.running(brake.probe, watchdog()):
        wait_for(lambda: brake.requests, 5, "a stop request")
        brake.beats(1.0)
        assert False not in brake.requests


def test_a_release_while_still_silent_is_stopped_again(ros):
    brake = Brake()
    with ros.running(brake.probe, watchdog()):
        wait_for(lambda: brake.requests == [True], 5, "a stop request")
        brake.state.publish(Bool(data=False))  # a person, or a restarted brake node
        wait_for(lambda: brake.requests == [True, True], 5, "another stop request")


def test_a_stop_is_not_lost_when_the_brake_node_comes_late(ros):
    brake = Brake(serve=False)
    with ros.running(brake.probe, watchdog()):
        settle(1.0)
        brake.serve()
        wait_for(lambda: True in brake.requests, 8, "the retried stop")


@pytest.mark.parametrize(
    "build,bad",
    [
        (heartbeat, {"rate": 0.0}),
        (watchdog, {"timeout": 0.0}),
        (watchdog, {"retry_period": -1.0}),
        (prober, {"smoothing": 1.5}),
        (supervisor, {"peer_address": ""}),
    ],
)
def test_a_wrong_setting_is_refused(ros, build, bad):
    with pytest.raises((ValueError, RuntimeError)):
        build(**bad)


def test_a_missing_setting_is_named(ros):
    with pytest.raises(ValueError, match="rate is not set"):
        LinkHeartbeatNode()


class Commands:
    def __init__(self, answers):
        self.answers, self.pinged, self.restarted = answers, [], []

    def ping(self, host):
        self.pinged.append(host)
        return self.answers

    def restart(self, command):
        self.restarted.append(command)
        return True


def test_the_supervisor_restarts_a_stuck_bridge_once(ros):
    commands = Commands(answers=True)
    with ros.running(supervisor(commands, silent_after=0.5, cooldown=60.0)):
        wait_for(lambda: commands.restarted, 8, "the restart command")
        settle(2.5)
    assert len(commands.restarted) == 1 and commands.pinged == ["127.0.0.1"]


def test_the_supervisor_leaves_a_bridge_alone_when_the_radio_is_down(ros):
    commands = Commands(answers=False)
    with ros.running(supervisor(commands, silent_after=0.5, cooldown=1.0)):
        settle(3.0)
    assert commands.pinged and not commands.restarted


def test_probes_returned_by_the_echo_give_a_round_trip_and_an_ok_link(ros):
    probe = Probe("stats_probe")
    probe.listen("comms/link_stats", LinkStats)
    with ros.running(probe, prober(), LinkEchoNode()):
        wait_for(
            lambda: any(m.level == LinkStats.OK for m in probe.messages("comms/link_stats")),
            10,
            "an OK link",
        )
        last = probe.messages("comms/link_stats")[-1]
        assert 0 < last.rtt_ms < 500 and 0 < last.rtt_p95_ms < 500
        assert last.phy_mbps == -1.0


def test_probes_without_an_echo_keep_the_link_lost(ros):
    probe = Probe("stats_probe")
    probe.listen("comms/link_stats", LinkStats)
    probe.listen("comms/probe", LinkProbe, PROBE_QOS)
    with ros.running(probe, prober(reply_timeout=0.2)):
        wait_for(lambda: probe.count("comms/link_stats") >= 20, 10, "a second of link_stats")
        assert all(m.level == LinkStats.LOST for m in probe.messages("comms/link_stats"))
        assert all(m.rtt_ms == -1.0 for m in probe.messages("comms/link_stats"))
        seqs = [m.seq for m in probe.messages("comms/probe")]
        assert seqs == list(range(seqs[0], seqs[0] + len(seqs)))  # one more each time


NODES = [
    ("heartbeat", "link_heartbeat", heartbeat),
    ("watchdog", "link_watchdog", watchdog),
    ("supervisor", "bridge_supervisor", supervisor),
    ("probe", "link_probe", prober),
    ("echo", "link_echo", lambda: LinkEchoNode()),
]


@pytest.mark.parametrize("group,name,build", NODES)
def test_each_node_matches_its_contract(ros, group, name, build):
    watcher = Probe("contract_watcher")
    with ros.running(watcher, build()):
        contract = load_contract(CONTRACT, by=group)
        assert contract_problems(watcher, contract, [name], timeout=8) == []


@pytest.mark.parametrize("group,name,build", NODES[:4])
def test_the_parameter_file_has_no_misspelt_names(ros, group, name, build):
    node = build()
    try:
        assert unknown_parameters(node, yaml_parameters(FILE, name)) == []
    finally:
        node.destroy_node()
