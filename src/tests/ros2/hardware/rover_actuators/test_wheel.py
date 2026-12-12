"""The actuator node of one wheel board (fr_actuator: board_actuator_node, class wheel) as a
process: hw/drive/fr/duty in, frames on can/fr/tx. No bus needed. The parameters are the
wheel_actuator block of wheels.yaml and what rover_configs writes for fr, given here.

wheels.yaml sets obey_brake false: drive_actuator passes the braking effort of a brake (the motors
hold the wheels still) and the wheel node sends that duty on. The guard is tested with obey_brake
true, which the tests ask for by `follows`."""

from contextlib import contextmanager

import pytest
from board_node import BoardNode
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.srv import ListParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHealth, CanFrame, CanHealth
from rover_node_kit.node.topic_names import BRAKE
from rover_test_utils import NodeProcess, Probe, settle, unknown_parameters, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from wheel_frames import HEARTBEAT, MOTORS, NODES, motors

pytestmark = pytest.mark.ros

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
NAME, STATUS = "fr_actuator", "fr_actuator: fr"


def field(offset, kind, scale):
    return {"offset": offset, "type": kind, "scale": scale}


# what rover_configs writes for fr: configs/can/classes/wheel.yaml, nodes.yaml, buses.yaml
FR = {
    "class": "wheel",
    "device": "fr",
    "node_id": NODES["fr"],
    "id_shift": 5,
    "motors": {
        "type": MOTORS,
        "length": 5,
        "drive": field(0, "int16", 0.001),
        "steer": field(2, "int16", 0.001),
        "sequence": field(4, "uint8", 1.0),
    },
    "heartbeat": {
        "type": HEARTBEAT,
        "length": 2,
        "period": 0.1,
        "value_max": 252,
        "first": field(0, "uint8", 1.0),
        "second": field(1, "uint8", 1.0),
    },
}
NODE = BoardNode(NAME, "wheels.yaml", "wheel_actuator", FR)


def duty(drive=0.1, steer=-0.5, wheel="fr"):
    return JointState(name=[f"{wheel}_drive", f"{wheel}_steer"], effort=[drive, steer])


class Board(Probe):
    """The CAN driver's side of the node: records can/fr/tx. Also plays can_manager's report."""

    def __init__(self, follows=False):
        super().__init__("wheel_probe")
        self.follows = follows  # the node under test subscribes to safety/brake
        self.command = self.create_publisher(JointState, "hw/drive/fr/duty", 1)
        self.health = self.create_publisher(CanHealth, "can/health", LATCHED)
        self.brake = self.create_publisher(Bool, BRAKE, 10)
        self.listen("can/fr/tx", CanFrame, 1000)
        self.listen("diagnostics", DiagnosticArray)

    def ready(self):
        return (
            self.command.get_subscription_count()
            and self.health.get_subscription_count()
            and (self.brake.get_subscription_count() or not self.follows)
            and self.count_publishers("can/fr/tx")
        )

    def sent(self, *kinds):
        return [m for m in self.messages("can/fr/tx") if m.type in kinds]

    def newest(self):
        """The five bytes of the newest motors frame, empty before the first."""
        frames = self.sent(MOTORS)
        return bytes(frames[-1].data[:5]) if frames else b""

    def stopped(self):
        """The newest motors frame has no duty and a sequence number (a stop frame)."""
        return self.newest()[:4] == bytes(4) and self.newest()[4:] != b""

    def statuses(self):
        return [s for m in self.messages("diagnostics") for s in m.status if s.name == STATUS]

    def refused(self):
        rows = self.statuses()
        return int({v.key: v.value for v in rows[-1].values}["refused"]) if rows else None


@contextmanager
def running(ros, follows=False, **params):
    """The node and a probe. follows: the node obeys safety/brake (the file says false)."""
    probe = Board(follows)
    if follows:
        params["obey_brake"] = "true"
    with ros.running(probe), NodeProcess(NODE.argv(**params)) as node:
        wait_for(probe.ready, 15.0, "the wheel actuator node")
        settle(0.3)  # discovery of the other direction
        yield probe, node


@pytest.mark.limit(30)
def test_a_duty_on_hw_drive_fr_duty_becomes_a_motors_frame_on_can_fr_tx(ros):
    with running(ros) as (probe, _):
        probe.command.publish(duty())
        wait_for(lambda: probe.sent(MOTORS), 10.0, "a motors frame")
        frame = probe.sent(MOTORS)[0]
        assert frame.node_id == NODES["fr"]
        assert bytes(frame.data[: frame.length]) == motors(100, -500, 1)
        probe.command.publish(duty(0.2, 0.3))
        wait_for(lambda: probe.newest() == motors(200, 300, 2), 10.0, "the next sequence")


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    "setting,expected",
    [("drive.invert", motors(-100, -500, 1)), ("steer.invert", motors(100, 500, 1))],
)
def test_an_invert_turns_only_its_motor(ros, setting, expected):
    """directions.yaml gives each wheel board drive.invert and steer.invert: the duty of that
    motor is sent with the other sign, the other motor and the sensors are not touched."""
    with running(ros, **{setting: True}) as (probe, _):
        probe.command.publish(duty())
        wait_for(lambda: probe.sent(MOTORS), 10.0, "a motors frame")
        assert probe.newest() == expected


@pytest.mark.limit(40)
def test_a_missing_or_not_finite_joint_is_refused(ros):
    with running(ros) as (probe, node):
        bad = [
            duty(drive=float("nan")),
            duty(steer=1.5),
            JointState(name=["fr_drive"], effort=[0.1]),
            duty(wheel="fl"),  # another wheel's duty
            JointState(),
        ]
        # one at a time: the node keeps only the newest command, a busy machine drops the rest
        for count, msg in enumerate(bad, 1):
            probe.command.publish(msg)
            wait_for(lambda n=count: probe.refused() == n, 10.0, f"{count} refused commands")
        assert probe.sent(MOTORS) == []
        assert node.alive(), node.output()

        def sent():
            probe.command.publish(duty())
            settle(0.1)
            return probe.sent(MOTORS)

        wait_for(sent, 10.0, "a motors frame")


@pytest.mark.limit(30)
def test_the_heartbeat_goes_to_the_board(ros):
    with running(ros) as (probe, _):
        wait_for(lambda: len(probe.sent(HEARTBEAT)) > 10, 15.0, "heartbeats")
        beats = probe.sent(HEARTBEAT)
        assert {m.node_id for m in beats} == {NODES["fr"]} and {m.length for m in beats} == {2}
        assert len({tuple(m.data[:2]) for m in beats}) > 1  # random


@pytest.mark.limit(60)
def test_a_silent_board_is_held_and_counted_until_it_answers(ros):
    def report(probe, state, board="fr"):
        probe.health.publish(CanHealth(boards=[BoardHealth(name=board, state=state)]))
        settle(0.3)

    with running(ros, health_timeout=60.0, command_timeout=60.0) as (probe, _):
        for state in (BoardHealth.LOST, BoardHealth.UNHEALTHY, BoardHealth.STOPPED):
            report(probe, state)
            before = probe.refused() or 0
            probe.command.publish(duty())
            wait_for(lambda b=before: probe.refused() == b + 1, 10.0, "a held command")
        assert probe.sent(MOTORS) == []
        report(probe, BoardHealth.LOST, board="fl")  # another board's report
        report(probe, BoardHealth.HEALTHY)
        probe.command.publish(duty())
        wait_for(lambda: probe.newest() == motors(100, -500, 1), 10.0, "duty again")
        assert probe.statuses()[-1].level == DiagnosticStatus.OK


@pytest.mark.limit(40)
def test_a_brake_gives_zero_duty_and_its_release_lets_duty_through(ros):
    with running(ros, follows=True) as (probe, _):
        probe.command.publish(duty())
        wait_for(lambda: probe.newest() == motors(100, -500, 1), 10.0, "the duty")
        probe.brake.publish(Bool(data=True))  # no command is needed for the stop
        wait_for(probe.stopped, 10.0, "zero duty")
        probe.command.publish(duty())  # a command held down by the operator
        settle(0.5)
        assert probe.stopped()
        probe.brake.publish(Bool(data=False))

        def duty_again():
            # sent on every try: the command can arrive before the release and is then refused
            probe.command.publish(duty())
            return probe.newest()[:4] == motors(100, -500)[:4]

        wait_for(duty_again, 10.0, "duty again")


@pytest.mark.limit(40)
def test_a_held_board_is_still_sent_the_stop_of_a_brake(ros):
    with running(ros, follows=True, health_timeout=60.0) as (probe, _):
        probe.health.publish(CanHealth(boards=[BoardHealth(name="fr", state=BoardHealth.LOST)]))
        settle(0.5)
        probe.command.publish(duty())
        wait_for(lambda: probe.refused() == 1, 10.0, "the held command")
        probe.brake.publish(Bool(data=True))
        wait_for(probe.stopped, 10.0, "a stop frame")


@pytest.mark.limit(40)
def test_as_shipped_the_node_does_not_hear_the_brake_and_the_drives_duty_passes(ros):
    """The drive holds the wheels with the braking effort of a brake: the node sends it on."""
    assert NODE.params["obey_brake"] is False
    with running(ros) as (probe, _):
        assert probe.brake.get_subscription_count() == 0  # no subscription is made
        probe.brake.publish(Bool(data=True))
        settle(1.0)
        probe.command.publish(duty())
        wait_for(lambda: probe.newest() == motors(100, -500, 1), 10.0, "duty with a brake on")


def test_a_silent_drive_command_is_warned_about_until_it_returns(ros):
    with running(ros, command_timeout=0.4, diagnostics_rate=20.0) as (probe, _):
        wait_for(probe.statuses, 5.0, "a status")
        settle(1.0)
        assert probe.statuses()[-1].level == DiagnosticStatus.OK  # idle before any command
        timer = probe.create_timer(0.05, lambda: probe.command.publish(duty()))
        wait_for(lambda: probe.sent(MOTORS), 5.0, "a motors frame")
        timer.cancel()
        last = lambda: probe.statuses()[-1]  # noqa: E731
        wait_for(lambda: last().level == DiagnosticStatus.WARN, 5.0, "the warning")
        assert last().message == "duty command silent"
        timer.reset()
        wait_for(lambda: last().level == DiagnosticStatus.OK, 5.0, "ok again")


@pytest.mark.limit(30)
def test_every_parameter_of_the_file_is_declared(ros):
    probe = Probe("parameter_probe")
    client = probe.create_client(ListParameters, f"{NAME}/list_parameters")
    with ros.running(probe), NodeProcess(NODE.argv()):
        wait_for(client.service_is_ready, 15.0, f"{NAME}/list_parameters")
        future = client.call_async(ListParameters.Request())
        wait_for(future.done, 10.0, "the parameter list")
        names = future.result().result.names

        class Declared:
            def get_parameters_by_prefix(self, prefix):
                return dict.fromkeys(names)

        flat = yaml_flat(NODE.params)
        assert unknown_parameters(Declared(), flat) == []


def yaml_flat(tree, prefix=""):
    out = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            out.update(yaml_flat(value, f"{prefix}{key}."))
        else:
            out[f"{prefix}{key}"] = value
    return out


@pytest.mark.limit(30)
@pytest.mark.parametrize(
    "name,value,word",
    [
        ("motors.drive.type", "int12", "type"),
        ("motors.sequence.offset", 7, "offset"),
        ("heartbeat.period", 0.0, "period"),
        ("heartbeat.value_max", 300, "value_max"),
        ("health_timeout", 0.0, "health_timeout"),
        ("node_id", 300, "node_id"),
        ("class", "wing", "class is wing, which this node does not serve"),
    ],
)
def test_a_bad_parameter_stops_the_node_and_names_it(ros, name, value, word):
    with NodeProcess(NODE.argv(**{name: value})) as node:
        code = node.wait_exit(15.0)
        assert code not in (None, 0), node.output()
        assert word in node.output(), node.output()
