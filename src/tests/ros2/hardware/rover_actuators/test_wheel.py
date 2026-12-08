"""The wheel_actuator node as a process: commands in, frames on can/tx. No bus needed."""

import time
from contextlib import contextmanager

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.srv import ListParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHealth, CanFrame, CanHealth, DriveCommand
from rover_test_utils import (
    NodeProcess,
    Probe,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from wheel_common import CHECK, CONFIG, DRIVE, HEARTBEAT, NODES, STEER, argv, command

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class Board(Probe):
    """The CAN driver's side of the node: records can/<w>/tx. Also plays can_manager's report."""

    def __init__(self):
        super().__init__("wheel_probe")
        self.command = self.create_publisher(DriveCommand, "drive_command", 1)
        self.health = self.create_publisher(CanHealth, "can/health", LATCHED)
        for w in NODES:
            self.listen(f"can/{w}/tx", CanFrame, 1000)
        self.listen("diagnostics", DiagnosticArray)

    def ready(self):
        return (
            self.command.get_subscription_count()
            and self.health.get_subscription_count()
            and all(self.count_publishers(f"can/{w}/tx") for w in NODES)
        )

    def sent(self, *kinds):
        return [m for w in NODES for m in self.messages(f"can/{w}/tx") if m.type in kinds]

    def sent_by(self, wheel):
        return self.messages(f"can/{wheel}/tx")

    def statuses(self, wheel):
        return [
            s
            for m in self.messages("diagnostics")
            for s in m.status
            if s.name == f"wheel_actuator: {wheel}"
        ]

    def refused(self, wheel):
        rows = self.statuses(wheel)
        return int({v.key: v.value for v in rows[-1].values}["refused"]) if rows else None


@contextmanager
def running(ros, **params):
    probe = Board()
    with ros.running(probe), NodeProcess(argv(**params)) as node:
        wait_for(probe.ready, 15.0, "the wheel actuator node")
        settle(0.3)  # discovery of the other direction
        yield probe, node


@pytest.mark.limit(40)
def test_the_sensor_check_is_asked_for(ros):
    with running(ros, **{"sensor_check_request.period": 0.1}) as (probe, _):
        wait_for(lambda: all(probe.sent_by(w) and probe.sent(CHECK) for w in NODES), 10.0)
        wait_for(lambda: len(probe.sent(CHECK)) >= 12, 10.0, "periodic requests")
        assert {(m.node_id, m.length) for m in probe.sent(CHECK)} == {(n, 0) for n in range(1, 5)}


@pytest.mark.limit(30)
def test_the_sensor_check_can_be_switched_off(ros):
    with running(ros, **{"sensor_check_request.period": 0.0}) as (probe, _):
        settle(1.5)
        assert probe.sent(CHECK) == []


@pytest.mark.limit(30)
def test_a_drive_command_becomes_two_frames_per_board(ros):
    with running(ros) as (probe, _):
        probe.command.publish(command())
        wait_for(lambda: len(probe.sent(DRIVE, STEER)) >= 8, 10.0, "eight pwm frames")
        for w, node in NODES.items():  # every frame is on its own board's topic
            assert {m.node_id for m in probe.sent_by(w)} == {node}
        got = {(m.node_id, m.type): (m.length, list(m.data[:2])) for m in probe.sent(DRIVE, STEER)}
        assert got == {
            (1, DRIVE): (2, [1, 10]),
            (2, DRIVE): (2, [0, 20]),
            (3, DRIVE): (2, [1, 30]),
            (4, DRIVE): (2, [0, 40]),
            (1, STEER): (2, [0, 50]),
            (2, STEER): (2, [1, 60]),
            (3, STEER): (2, [0, 70]),
            (4, STEER): (2, [1, 80]),
        }


@pytest.mark.limit(40)
def test_a_wrong_drive_command_sends_nothing(ros):
    with running(ros) as (probe, node):
        bad = [
            command(drive=(1, 2, 3)),
            command(drive=(1, 2, 3, 4, 5)),
            command(drive=(0, 0, 0, 256)),
            command(steer=(-1, 0, 0, 0)),
            DriveCommand(),
        ]

        # one at a time: the node keeps only the newest drive_command, a busy machine drops the rest
        for count, msg in enumerate(bad, 1):
            probe.command.publish(msg)
            wait_for(
                lambda n=count: probe.refused("fr") == n,
                10.0,
                f"{count} refused commands in diagnostics",
            )
        assert probe.sent(DRIVE, STEER) == []
        assert node.alive(), node.output()
        probe.command.publish(command(drive=(255, 0, 0, 0)))
        wait_for(lambda: len(probe.sent(DRIVE, STEER)) >= 8, 10.0, "eight pwm frames")


@pytest.mark.limit(30)
def test_the_heartbeat_numbers_are_random_and_one_apart_for_each_board(ros):
    with running(ros) as (probe, _):
        wait_for(lambda: len(probe.sent(HEARTBEAT)) > 60, 15.0, "heartbeats")
        beats = {w: [m for m in probe.sent_by(w) if m.type == HEARTBEAT] for w in NODES}
        assert all(m.length == 2 for v in beats.values() for m in v)
        assert len({tuple(m.data[:2]) for m in beats["fr"]}) > 1  # random
        # one pair of random numbers for all, plus 0 (fr) to 3 (bl)
        pairs = [tuple(m.data[:2]) for m in beats["fr"][:15]]
        others = {tuple(m.data[:2]) for m in beats["bl"]}
        assert sum((x + 3, y + 3) in others for x, y in pairs) >= 12


@pytest.mark.limit(60)
def test_commands_to_a_silent_board_are_counted_from_can_health(ros):
    states = {
        "fr": BoardHealth.UNHEALTHY,
        "fl": BoardHealth.LOST,
        "br": BoardHealth.STOPPED,
        "bl": BoardHealth.HEALTHY,
    }

    def report(probe, **changed):
        boards = [BoardHealth(name=n, state=s) for n, s in {**states, **changed}.items()]
        probe.health.publish(CanHealth(boards=boards))
        settle(0.2)

    with running(ros, health_timeout=1.5) as (probe, _):

        def three_commands():
            before = len(probe.sent(DRIVE))
            for i in range(3):
                probe.command.publish(command(drive=(1, 2, 3, 4)))
                wait_for(
                    lambda n=before + 4 * (i + 1): len(probe.sent(DRIVE)) >= n, 5.0, "still sent"
                )

        def counts(expected):
            seen = len(probe.messages("diagnostics"))
            wait_for(lambda: len(probe.messages("diagnostics")) >= seen + 2, 5.0, "diagnostics")
            assert {w: probe.refused(w) for w in NODES} == expected

        three_commands()  # no report yet: nothing is counted
        counts(dict.fromkeys(NODES, 0))
        report(probe)
        three_commands()
        counts({"fr": 3, "fl": 3, "br": 3, "bl": 0})
        report(probe, fr=BoardHealth.UNKNOWN, fl=BoardHealth.HEALTHY)
        three_commands()
        counts({"fr": 3, "fl": 3, "br": 6, "bl": 0})
        time.sleep(1.8)  # the report is stale
        three_commands()
        counts({"fr": 3, "fl": 3, "br": 6, "bl": 0})
        assert all(probe.statuses(w)[-1].level == DiagnosticStatus.OK for w in NODES)


@pytest.mark.limit(40)
def test_a_report_made_before_the_start_is_received(ros):
    probe = Board()
    probe.health.publish(CanHealth(boards=[BoardHealth(name="fr", state=BoardHealth.LOST)]))
    with ros.running(probe), NodeProcess(argv(health_timeout=60.0)):
        wait_for(probe.ready, 15.0, "the wheel actuator node")
        settle(0.5)
        probe.command.publish(command())
        wait_for(lambda: probe.refused("fr") == 1, 10.0, "the latched report")


@pytest.mark.limit(30)
def test_a_layout_change_needs_only_parameters(ros):
    changes = {"node_id.fr": 9, "drive_pwm.type": 12, "drive_pwm.direction.offset": 1,
               "drive_pwm.pwm.offset": 0}  # fmt: skip
    with running(ros, **changes) as (probe, _):
        probe.command.publish(command())
        wait_for(lambda: any(m.node_id == 9 for m in probe.sent(12)), 10.0, "node id 9")
        assert list(next(m for m in probe.sent(12) if m.node_id == 9).data[:2]) == [10, 1]


@pytest.mark.limit(30)
def test_every_parameter_of_the_file_is_declared(ros):
    probe = Probe("parameter_probe")
    client = probe.create_client(ListParameters, "wheel_actuator/list_parameters")
    with ros.running(probe), NodeProcess(argv()):
        wait_for(client.service_is_ready, 15.0, "wheel_actuator/list_parameters")
        future = client.call_async(ListParameters.Request())
        wait_for(future.done, 10.0, "the parameter list")
        names = future.result().result.names

        class Declared:
            def get_parameters_by_prefix(self, prefix):
                return dict.fromkeys(names)

        params = yaml_parameters(CONFIG, "wheel_actuator")
        assert params
        assert unknown_parameters(Declared(), params) == []


@pytest.mark.limit(30)
@pytest.mark.parametrize(
    "name,value",
    [
        ("drive_pwm.pwm.type", "int12"),
        ("steer_pwm.pwm.offset", 7),
        ("sensor_check_request.period", -1.0),
        ("heartbeat.period", 0.0),
        ("heartbeat.value_max", 300),
        ("health_timeout", 0.0),
        ("node_id.fr", 300),
    ],
)
def test_a_bad_parameter_stops_the_node(ros, name, value):
    with NodeProcess(argv(**{name: value})) as node:
        code = node.wait_exit(15.0)
        assert code not in (None, 0), node.output()
        assert name.split(".")[-1] in node.output(), node.output()


def test_a_silent_drive_command_is_warned_about_by_name_until_it_returns(ros):
    probe = Board()
    command_line = argv() + ["-p", "command_timeout:=0.4", "-p", "diagnostics_rate:=20.0"]
    with ros.running(probe), NodeProcess(command_line):
        wait_for(probe.ready, 10.0, "wheel_actuator")

        def last():
            found = probe.statuses("fl")
            return found[-1] if found else None

        wait_for(last, 5.0, "a status")
        settle(1.0)
        assert last().level == DiagnosticStatus.OK  # idle before any command
        timer = probe.create_timer(0.05, lambda: probe.command.publish(command()))
        wait_for(lambda: probe.sent(DRIVE), 5.0, "a drive frame")
        timer.cancel()
        wait_for(lambda: last().level == DiagnosticStatus.WARN, 5.0, "the warning")
        assert last().message == "drive_command silent"
        timer.reset()
        wait_for(lambda: last().level == DiagnosticStatus.OK, 5.0, "ok again")
