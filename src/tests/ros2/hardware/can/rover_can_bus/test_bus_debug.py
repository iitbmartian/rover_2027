"""The debugging tools of can_bus: the bus_stats topic, the dump service and the frame trace. Tests
that need the bus are skipped where vcan0 does not exist."""

# ruff: noqa: F811  (the pytest fixtures are imported and then named as arguments)

import pytest
from can_boards import CHANNEL, NO_CHANNEL, can_id
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rover_msgs.msg import CanBusStats
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from std_srvs.srv import Trigger
from test_can_bus import (  # noqa: F401  (boards is a fixture)
    COMMAND,
    DEVICES,
    DRIVE_FR,
    MOTORS,
    boards,
    frame,
    node_argv,
    running_node,
)

pytestmark = pytest.mark.ros

DRIVER_NODE = "can_bus_can0"
STATS = "can/can0/bus_stats"
DUMP = f"{DRIVER_NODE}/dump"


def newest(probe):
    """The newest bus_stats message, None before the first."""
    rows = probe.messages(STATS)
    return rows[-1] if rows else None


def board_of(stats, name):
    return next(b for b in stats.boards if b.name == name)


def dump_text(probe, timeout=5.0):
    answer = probe.call(Trigger, DUMP, Trigger.Request(), timeout)
    assert answer.success
    return answer.message


def set_array(probe, name, words):
    value = ParameterValue(type=ParameterType.PARAMETER_STRING_ARRAY, string_array_value=words)
    request = SetParameters.Request(parameters=[Parameter(name=name, value=value)])
    return probe.call(SetParameters, f"{DRIVER_NODE}/set_parameters", request).results[0]


def set_text(probe, name, text):
    value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=text)
    request = SetParameters.Request(parameters=[Parameter(name=name, value=value)])
    return probe.call(SetParameters, f"{DRIVER_NODE}/set_parameters", request).results[0]


@pytest.mark.limit(40)
def test_bus_stats_names_the_bus_and_lists_every_board(ros, boards):
    probe = Probe()
    probe.listen(STATS, CanBusStats)
    with running_node(ros, probe):
        wait_for(lambda: newest(probe) is not None, 10.0, "a bus_stats message")
        stats = newest(probe)
        assert stats.bus == CHANNEL
        assert stats.connected and not stats.bus_off
        assert {b.name: b.node_id for b in stats.boards} == DEVICES
        assert stats.header.stamp.sec > 0 or stats.header.stamp.nanosec > 0


@pytest.mark.limit(40)
def test_bus_stats_counts_what_a_board_sends_and_hears(ros, boards):
    probe = Probe()
    probe.listen(STATS, CanBusStats)
    with running_node(ros, probe) as (_, tx):

        def heard():
            boards.send(can_id(1, 1))  # a frame of fr's own
            stats = newest(probe)
            return stats is not None and board_of(stats, "fr").rx_frames > 0

        wait_for(heard, 10.0, "frames of fr in bus_stats")
        tx.publish(frame(1, MOTORS, COMMAND))
        boards.wait_for_frame(DRIVE_FR, COMMAND)

        def sent():
            stats = newest(probe)
            return (
                stats is not None and board_of(stats, "fr").sent > 0 and stats.tx_latency_us_max > 0
            )

        wait_for(sent, 10.0, "the sent frame and its latency in bus_stats")
        stats = newest(probe)
        assert stats.sent >= board_of(stats, "fr").sent
        assert board_of(stats, "fl").rx_frames <= stats.received


@pytest.mark.limit(40)
def test_a_refused_frame_is_counted_for_its_board_and_reason(ros, boards):
    probe = Probe()
    probe.listen(STATS, CanBusStats)
    with running_node(ros, probe) as (_, tx):
        tx.publish(frame(1, MOTORS, [1, 2]))  # the motors frame has five bytes

        def counted():
            stats = newest(probe)
            return stats is not None and board_of(stats, "fr").refused_wrong_length > 0

        wait_for(counted, 10.0, "the refusal in bus_stats")
        stats = newest(probe)
        assert stats.refused >= 1
        assert board_of(stats, "fl").refused_wrong_length == 0
        assert "refused on the tx topic of fr: wrong length" in dump_text(probe)


@pytest.mark.limit(40)
def test_the_dump_answers_while_the_driver_runs(ros, boards):
    probe = Probe()
    with running_node(ros, probe):
        text = dump_text(probe)
        assert text.startswith(f"{DRIVER_NODE}: active")
        assert f"  channel {CHANNEL}" in text
        assert "  connected yes" in text
        assert "  fr (node 1)" in text
        assert f"driver started on {CHANNEL}" in text


@pytest.mark.limit(30)
def test_the_dump_answers_while_the_driver_is_not_active_and_lists_no_boards(ros):
    probe = Probe()
    probe.listen(STATS, CanBusStats)
    client = probe.create_client(ChangeState, f"{DRIVER_NODE}/change_state")
    with ros.running(probe), NodeProcess(node_argv(NO_CHANNEL, autostart="false")):
        text = dump_text(probe, 15.0)
        assert text.startswith(f"{DRIVER_NODE}: unconfigured")
        assert "  driver not running" in text
        assert "boards:\n  none\n" in text

        wait_for(client.service_is_ready, 10.0, "the lifecycle service")
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_CONFIGURE
        future = client.call_async(request)
        wait_for(future.done, 5.0, "the transition")
        assert future.result().success
        text = dump_text(probe)
        assert text.startswith(f"{DRIVER_NODE}: inactive")
        assert "  fr (node 1)" in text
        assert "  driver not running" in text
        settle(1.0)
        assert probe.count(STATS) == 0  # nothing to count while the driver does not run


@pytest.mark.limit(40)
def test_the_frame_trace_logs_the_listed_boards_under_the_rx_and_tx_loggers(ros, boards):
    probe = Probe()
    with running_node(ros, probe, **{"trace.throttle": 0.0}) as (node, tx):
        assert set_text(probe, "trace.direction", "both").successful
        assert set_array(probe, "trace.boards", ["fr"]).successful
        tx.publish(frame(1, MOTORS, COMMAND))

        def traced():
            boards.send(can_id(1, 1))
            output = node.output()
            return f"{DRIVER_NODE}.rx]" in output and f"{DRIVER_NODE}.tx]" in output

        wait_for(traced, 10.0, "trace lines of fr on the rx and tx loggers")
        output = node.output()
        assert "fr rx type 1" in output
        assert "fr tx type 9 length 5 data 01 64 00 00 01" in output
        assert "fl rx" not in output and "fl tx" not in output


@pytest.mark.limit(30)
def test_the_trace_settings_are_checked(ros, boards):
    probe = Probe()
    with running_node(ros, probe):
        unknown = set_array(probe, "trace.boards", ["nobody"])
        assert not unknown.successful and "nobody" in unknown.reason
        wrong = set_text(probe, "trace.direction", "up")
        assert not wrong.successful and "trace.direction" in wrong.reason
        assert set_array(probe, "trace.boards", [""]).successful  # an empty name switches it off
