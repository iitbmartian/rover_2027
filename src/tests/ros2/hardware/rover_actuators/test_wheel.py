"""The wheel_actuator node (the generic board node with the wheel shape) as a process: commands in,
frames on can/tx. No bus needed.

wheels.yaml sets obey_estop false: drive_actuator passes the braking effort of an e-stop (the motors
hold the wheels still) and the wheel node sends that duty on. The guard is tested with obey_estop
true, which the tests ask for by `follows`."""

import time
from contextlib import contextmanager

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.srv import ListParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHealth, CanFrame, CanHealth
from rover_node_kit.node.topic_names import ESTOP
from rover_test_utils import (
    NodeProcess,
    Probe,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from wheel_common import CONFIG, HEARTBEAT, MOTORS, NODES, argv, command, motors

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class Board(Probe):
    """The CAN driver's side of the node: records can/<w>/tx. Also plays can_manager's report."""

    def __init__(self, follows=False):
        super().__init__("wheel_probe")
        self.follows = follows  # the node under test subscribes to safety/estop
        self.command = self.create_publisher(JointState, "hw/drive/duty", 1)
        self.health = self.create_publisher(CanHealth, "can/health", LATCHED)
        self.estop = self.create_publisher(Bool, ESTOP, 10)
        for w in NODES:
            self.listen(f"can/{w}/tx", CanFrame, 1000)
        self.listen("diagnostics", DiagnosticArray)

    def ready(self):
        return (
            self.command.get_subscription_count()
            and self.health.get_subscription_count()
            and (self.estop.get_subscription_count() or not self.follows)
            and all(self.count_publishers(f"can/{w}/tx") for w in NODES)
        )

    def sent(self, *kinds):
        return [m for w in NODES for m in self.messages(f"can/{w}/tx") if m.type in kinds]

    def sent_by(self, wheel):
        return self.messages(f"can/{wheel}/tx")

    def newest(self, wheel):
        """The five bytes of the newest motors frame of a board, empty before the first."""
        frames = [m for m in self.sent_by(wheel) if m.type == MOTORS]
        return bytes(frames[-1].data[:5]) if frames else b""

    def stopped(self):
        """Every board's newest motors frame has no duty and a sequence number (a stop frame)."""
        return all(self.newest(w)[:4] == bytes(4) and self.newest(w)[4:] != b"" for w in NODES)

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
def running(ros, released=False, follows=False, **params):
    """The node and a probe. follows: the node obeys safety/estop (obey_estop true, the file says
    false). released: the probe plays the estop node, released at 5 Hz."""
    probe = Board(follows)
    with ros.running(probe):
        if released:
            probe.released = probe.create_timer(0.2, lambda: probe.estop.publish(Bool(data=False)))
        with NodeProcess(argv(**({"obey_estop": "true"} if follows else {}), **params)) as node:
            wait_for(probe.ready, 15.0, "the wheel actuator node")
            settle(0.3)  # discovery of the other direction
            yield probe, node


@pytest.mark.limit(30)
def test_a_duty_command_becomes_one_motors_frame_per_board(ros):
    with running(ros) as (probe, _):
        probe.command.publish(command())
        wait_for(lambda: len(probe.sent(MOTORS)) >= 4, 10.0, "four motors frames")
        for w, node in NODES.items():  # every frame is on its own board's topic
            assert {m.node_id for m in probe.sent_by(w)} == {node}
        got = {m.node_id: bytes(m.data[: m.length]) for m in probe.sent(MOTORS)}
        assert got == {
            1: motors(100, -500, 1),
            2: motors(200, 600, 1),
            3: motors(300, -700, 1),
            4: motors(400, 800, 1),
        }
        probe.command.publish(command())
        wait_for(lambda: len(probe.sent(MOTORS)) >= 8, 10.0, "the next four")
        assert {m.data[4] for m in probe.sent(MOTORS)} == {1, 2}


@pytest.mark.limit(40)
def test_a_wrong_duty_command_sends_nothing(ros):
    with running(ros) as (probe, node):
        short = command()
        short.effort = short.effort[:-1]
        bad = [
            command(drive=(0.0, 0.0, 0.0, 1.5)),
            command(steer=(float("nan"), 0.0, 0.0, 0.0)),
            short,
            JointState(),
        ]

        # one at a time: the node keeps only the newest command, a busy machine drops the rest
        for count, msg in enumerate(bad, 1):
            probe.command.publish(msg)
            wait_for(
                lambda n=count: probe.refused("fr") == n,
                10.0,
                f"{count} refused commands in diagnostics",
            )
        assert probe.sent(MOTORS) == []
        assert node.alive(), node.output()
        probe.command.publish(command())
        wait_for(lambda: len(probe.sent(MOTORS)) >= 4, 10.0, "four motors frames")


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
def test_a_board_that_does_not_answer_is_sent_no_duty_and_it_is_counted(ros):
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

    # command_timeout is out of the way: this test pauses its commands, and the warning about a
    # silent command (tested below) would otherwise take over the status checked at the end
    with running(ros, health_timeout=1.5, command_timeout=60.0) as (probe, _):

        def three_commands(answering):
            """Each command gives one motors frame to every board that is not held back."""
            before = len(probe.sent(MOTORS))
            for i in range(3):
                probe.command.publish(command())
                wait_for(
                    lambda n=before + answering * (i + 1): len(probe.sent(MOTORS)) >= n,
                    5.0,
                    "the frames of a command",
                )
            settle(0.2)
            assert len(probe.sent(MOTORS)) == before + 3 * answering  # nothing more, nothing old

        def counts(expected):
            seen = len(probe.messages("diagnostics"))
            wait_for(lambda: len(probe.messages("diagnostics")) >= seen + 2, 5.0, "diagnostics")
            assert {w: probe.refused(w) for w in NODES} == expected

        three_commands(4)  # no report yet: every board is sent, nothing is counted
        counts(dict.fromkeys(NODES, 0))
        report(probe)
        three_commands(1)  # only bl answers: the others wait for their heartbeat reply
        counts({"fr": 3, "fl": 3, "br": 3, "bl": 0})
        report(probe, fr=BoardHealth.UNKNOWN, fl=BoardHealth.HEALTHY)
        three_commands(3)  # fr is not judged yet and is sent, fl came back
        counts({"fr": 3, "fl": 3, "br": 6, "bl": 0})
        time.sleep(1.8)  # the report is stale
        three_commands(4)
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
    changes = {"node_id.fr": 9, "motors.type": 12, "motors.drive.offset": 2,
               "motors.steer.offset": 0}  # fmt: skip
    with running(ros, **changes) as (probe, _):
        probe.command.publish(command())
        wait_for(lambda: any(m.node_id == 9 for m in probe.sent(12)), 10.0, "node id 9")
        data = bytes(next(m for m in probe.sent(12) if m.node_id == 9).data[:5])
        assert data == motors(-500, 100, 1)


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
        ("motors.drive.type", "int12"),
        ("motors.sequence.offset", 7),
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


@pytest.mark.limit(30)
def test_the_file_of_another_class_stops_the_node_and_names_both(ros):
    with NodeProcess(argv(**{"class": "wrist"})) as node:
        code = node.wait_exit(15.0)
        assert code not in (None, 0), node.output()
        assert "class is wrist, but this node serves class wheel" in node.output(), node.output()


def test_a_silent_drive_command_is_warned_about_by_name_until_it_returns(ros):
    probe = Board()
    command_line = [*argv(), "-p", "command_timeout:=0.4", "-p", "diagnostics_rate:=20.0"]
    with ros.running(probe), NodeProcess(command_line):
        wait_for(probe.ready, 10.0, "wheel_actuator")

        def last():
            found = probe.statuses("fl")
            return found[-1] if found else None

        wait_for(last, 5.0, "a status")
        settle(1.0)
        assert last().level == DiagnosticStatus.OK  # idle before any command
        timer = probe.create_timer(0.05, lambda: probe.command.publish(command()))
        wait_for(lambda: probe.sent(MOTORS), 5.0, "a motors frame")
        timer.cancel()
        wait_for(lambda: last().level == DiagnosticStatus.WARN, 5.0, "the warning")
        assert last().message == "duty command silent"
        timer.reset()
        wait_for(lambda: last().level == DiagnosticStatus.OK, 5.0, "ok again")


@pytest.mark.limit(40)
def test_an_estop_gives_every_board_zero_duty_and_its_release_lets_duty_through(ros):
    with running(ros, follows=True) as (probe, _):
        probe.command.publish(command())
        wait_for(lambda: probe.newest("bl") == motors(400, 800, 1), 10.0, "the duty")
        probe.estop.publish(Bool(data=True))  # no command is needed for the stop
        wait_for(probe.stopped, 10.0, "zero duty on every board")
        probe.command.publish(command())  # a command held down by the operator
        settle(0.5)
        assert probe.stopped()
        probe.estop.publish(Bool(data=False))

        def duty_again():
            # at once after the release. Sent on every try: the command can
            # arrive before the release, which is on another topic, and is then refused
            probe.command.publish(command())
            return probe.newest("fr")[:4] == motors(100, -500)[:4]

        wait_for(duty_again, 10.0, "duty again")


@pytest.mark.limit(40)
def test_a_silent_estop_gives_zero_duty_without_a_command(ros):
    with running(ros, released=True, follows=True, estop_timeout=1.0) as (probe, _):
        probe.command.publish(command())
        wait_for(lambda: probe.newest("fr")[:4] == motors(100, -500)[:4], 10.0, "duty")
        probe.destroy_timer(probe.released)  # the estop node is gone
        wait_for(probe.stopped, 10.0, "the stop of a silent e-stop")
        probe.command.publish(command())
        settle(0.5)
        assert probe.stopped()


@pytest.mark.limit(40)
def test_as_shipped_the_node_does_not_hear_the_estop_and_the_drives_duty_passes(ros):
    """The drive holds the wheels with the braking effort of an e-stop: the node sends it on."""
    assert yaml_parameters(CONFIG, "wheel_actuator")["obey_estop"] is False
    with running(ros, estop_timeout=1.0) as (probe, _):
        assert probe.estop.get_subscription_count() == 0  # no subscription is made
        probe.estop.publish(Bool(data=True))
        settle(1.5)  # more than estop_timeout
        probe.command.publish(command())
        wait_for(lambda: probe.newest("br") == motors(300, -700, 1), 10.0, "duty with an e-stop on")
        assert not probe.stopped()


@pytest.mark.limit(40)
def test_as_shipped_a_silent_estop_is_not_judged_by_the_node(ros):
    """The silence is judged by drive_actuator (its estop_timeout), not here."""
    with running(ros, estop_timeout=1.0) as (probe, _):  # no estop node, 1 s of silence allowed
        settle(1.5)
        probe.command.publish(command())
        wait_for(lambda: probe.newest("fr") == motors(100, -500, 1), 10.0, "duty after the silence")
        settle(0.5)
        assert not probe.stopped()


@pytest.mark.limit(40)
def test_a_held_board_is_still_sent_the_stop_of_an_estop(ros):
    with running(ros, follows=True, health_timeout=60.0) as (probe, _):
        probe.health.publish(CanHealth(boards=[BoardHealth(name="fl", state=BoardHealth.LOST)]))
        settle(0.5)
        probe.command.publish(command())
        wait_for(lambda: probe.newest("fr") == motors(100, -500, 1), 10.0, "duty to the others")
        assert probe.newest("fl") == b""  # nothing sent to the board that does not answer
        probe.estop.publish(Bool(data=True))
        wait_for(probe.stopped, 10.0, "a stop frame for every board, fl too")
