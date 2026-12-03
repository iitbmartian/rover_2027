"""The wheel node as a process, with frames published on can/rx. No bus needed."""

import signal
from contextlib import contextmanager

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import CanFrame, DriveCommand, WheelEncoders
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Int8MultiArray
from wheel_common import (
    CHECK,
    CONFIG,
    DRIVE,
    HEARTBEAT,
    LIMIT,
    MOTOR,
    NODES,
    REPLY,
    SENSOR,
    STEER,
    answer,
    argv,
    command,
    frame,
    motor,
    sensor,
    sensor_check,
)

pytestmark = pytest.mark.ros


class Board(Probe):
    """The CAN driver's side of the node: publishes can/<w>/rx, records can/<w>/tx."""

    def __init__(self):
        super().__init__("wheel_probe")
        self.rx_pub = {w: self.create_publisher(CanFrame, f"can/{w}/rx", 1000) for w in NODES}
        self.command = self.create_publisher(DriveCommand, "drive_command", 1)
        for w in NODES:
            self.listen(f"can/{w}/tx", CanFrame, 1000)
        self.listen("diagnostics", DiagnosticArray)
        for w in NODES:
            self.listen(f"encoder_data_{w.upper()}", WheelEncoders, 1000)
            self.listen(f"sensor_check_{w}", Int8MultiArray, 1000)
            self.listen(f"ls_{w}", Int8MultiArray, 1000)

    def feed(self, wheel, kind, data, **kwargs):
        self.rx_pub[wheel].publish(frame(kind, data, NODES[wheel], **kwargs))

    def ready(self):
        return (
            all(p.get_subscription_count() for p in self.rx_pub.values())
            and self.command.get_subscription_count()
            and all(
                self.count_publishers(f"{base}{w}")
                for w in NODES
                for base in ("sensor_check_", "ls_")
            )
            and all(self.count_publishers(f"encoder_data_{w.upper()}") for w in NODES)
            and all(self.count_publishers(f"can/{w}/tx") for w in NODES)
        )

    def sent(self, *kinds):
        return [m for w in NODES for m in self.messages(f"can/{w}/tx") if m.type in kinds]

    def sent_by(self, wheel):
        return self.messages(f"can/{wheel}/tx")

    def statuses(self, wheel):
        return [
            s for m in self.messages("diagnostics") for s in m.status if s.name == f"wheel: {wheel}"
        ]


@contextmanager
def running(ros, **params):
    probe = Board()
    with ros.running(probe), NodeProcess(argv(**params)) as node:
        wait_for(probe.ready, 15.0, "the wheel node")
        settle(0.3)  # discovery of the other direction
        yield probe, node


@pytest.mark.limit(30)
def test_every_frame_becomes_readings_with_its_time(ros):
    with running(ros) as (probe, node):
        for i, wheel in enumerate(NODES):
            probe.feed(wheel, MOTOR, motor(-1 - i, 2, 3, -4), stamp=(7, i))
            probe.feed(wheel, SENSOR, sensor(0x0ABC, -25), stamp=(8, i))
            probe.feed(wheel, CHECK, sensor_check(as5600_status=0x37))  # magnet bit 5 set
            probe.feed(wheel, LIMIT, bytes([200, 0]))
        for i, wheel in enumerate(NODES):
            topic = f"encoder_data_{wheel.upper()}"
            first, second = probe.wait_for_messages(topic, 2)
            assert (first.header.stamp.sec, first.header.stamp.nanosec) == (7, i)
            assert (first.has_motor, first.has_sensor) == (True, False)
            assert (first.steer_quad, first.drive_quad) == (-1 - i, 2)
            assert (first.steer_current, first.drive_current) == (3, -4)
            assert second.header.stamp.sec == 8
            assert (second.has_motor, second.has_sensor) == (False, True)
            assert (second.steer_mag, second.steer_rate) == (0x0ABC, -25)
            probe.wait_for_messages(f"sensor_check_{wheel}")
            assert probe.data(f"sensor_check_{wheel}") == [[1, 1]]  # [mag_ok, imu_ok]
            probe.wait_for_messages(f"ls_{wheel}")
            assert probe.data(f"ls_{wheel}") == [[1, 0]]
        settle(0.5)
        for wheel in NODES:  # nothing is repeated
            assert probe.count(f"encoder_data_{wheel.upper()}") == 2
            assert probe.count(f"sensor_check_{wheel}") == 1
        assert_clean_exit(node.stop(signal.SIGINT), node.output())


@pytest.mark.limit(40)
def test_the_sensor_check_is_asked_for_and_its_reply_is_the_health(ros):
    with running(ros, **{"sensor_check_request.period": 0.1}) as (probe, _):
        wait_for(lambda: all(probe.sent_by(w) and probe.sent(CHECK) for w in NODES), 10.0)
        wait_for(lambda: len(probe.sent(CHECK)) >= 12, 10.0, "periodic requests")
        assert {(m.node_id, m.length) for m in probe.sent(CHECK)} == {(n, 0) for n in range(1, 5)}
        # a sensor frame says nothing about health: nothing is published before a reply
        probe.feed("fr", SENSOR, sensor(0, 0))
        probe.wait_for_messages("encoder_data_FR")
        assert probe.count("sensor_check_fr") == 0
        cases = [
            (sensor_check(), [1, 1]),
            (sensor_check(as5600_status=0x17), [0, 1]),  # bit 5 clear: no magnet
            (sensor_check(bno_ok=0), [1, 0]),
            (sensor_check(as5600_status=0, bno_status=0, bno_ok=0, i2c_errors=9), [0, 0]),
        ]
        for count, (data, health) in enumerate(cases, 1):
            probe.feed("fr", CHECK, data)
            probe.wait_for_messages("sensor_check_fr", count)
            assert probe.data("sensor_check_fr")[-1] == health

        def reported():
            rows = probe.statuses("fr")
            values = {v.key: v.value for v in rows[-1].values} if rows else {}
            return values.get("i2c_errors") == "9" and values.get("magnet_detected") == "false"

        wait_for(reported, 10.0, "the sensor check in diagnostics")


@pytest.mark.limit(30)
def test_the_sensor_check_can_be_switched_off(ros):
    with running(ros, **{"sensor_check_request.period": 0.0}) as (probe, _):
        settle(1.5)
        assert probe.sent(CHECK) == []


@pytest.mark.limit(30)
def test_a_burst_is_published_whole(ros):
    count = 500
    with running(ros) as (probe, _):
        for i in range(count):
            probe.feed("br", MOTOR, motor(0, i, 0, 0))
        probe.wait_for_messages("encoder_data_BR", count)
        assert [m.drive_quad for m in probe.messages("encoder_data_BR")] == list(range(count))


@pytest.mark.limit(30)
def test_short_frames_are_ignored_and_counted(ros):
    with running(ros) as (probe, node):
        for kind, data in ((MOTOR, bytes(7)), (SENSOR, bytes(3)), (LIMIT, bytes(1)), (REPLY, b"")):
            probe.feed("fl", kind, data)
        probe.feed("fl", 4, bytes(1))  # a type nobody reads, not counted
        probe.feed("fl", MOTOR, motor(5, 6))
        probe.wait_for_messages("encoder_data_FL")

        def counted():
            rows = probe.statuses("fl")
            return rows and {v.key: v.value for v in rows[-1].values}["ignored"] == "4"

        wait_for(counted, 10.0, "four short frames in diagnostics")
        values = {v.key: v.value for v in probe.statuses("fl")[-1].values}
        assert values == {"board": "fl", "decoded": "1", "ignored": "4", "refused": "0"}
        settle(0.2)
        assert probe.count("encoder_data_FL") == 1
        assert probe.count("ls_fl") == 0 and probe.count("sensor_check_fl") == 0
        assert node.alive(), node.output()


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

        def refused(count):
            rows = probe.statuses("fr")
            return rows and {v.key: v.value for v in rows[-1].values}["refused"] == str(count)

        # one at a time: the node keeps only the newest drive_command, a busy machine drops the rest
        for count, msg in enumerate(bad, 1):
            probe.command.publish(msg)
            wait_for(lambda n=count: refused(n), 10.0, f"{count} refused commands in diagnostics")
        assert probe.sent(DRIVE, STEER) == []
        assert node.alive(), node.output()
        probe.command.publish(command(drive=(255, 0, 0, 0)))
        wait_for(lambda: len(probe.sent(DRIVE, STEER)) >= 8, 10.0, "eight pwm frames")


@pytest.mark.limit(40)
def test_heartbeat_reports_silent_wrong_and_right_boards(ros):
    with running(ros) as (probe, _):
        answered = set()

        def respond():
            for msg in probe.sent(HEARTBEAT):
                key = (msg.node_id, msg.header.stamp.sec, msg.header.stamp.nanosec)
                if key in answered:
                    continue
                answered.add(key)
                if msg.node_id == NODES["fr"]:
                    probe.feed("fr", REPLY, answer(msg.data))
                elif msg.node_id == NODES["fl"]:
                    probe.feed("fl", REPLY, bytes([255, 255]))  # a sum nobody asked for

        def level(wheel):
            rows = probe.statuses(wheel)
            return (rows[-1].level, rows[-1].message) if rows else (None, "")

        def reported():
            respond()
            return (
                level("fr")[0] == DiagnosticStatus.OK
                and "wrong" in level("fl")[1]
                and "silent" in level("br")[1]
                and level("br")[0] == DiagnosticStatus.ERROR
                and level("fl")[0] == DiagnosticStatus.ERROR
            )

        wait_for(lambda: reported() and len(probe.sent(HEARTBEAT)) > 40, 20.0, "the three states")
        beats = [m for m in probe.sent(HEARTBEAT) if m.node_id == 1]
        assert all(m.length == 2 for m in beats)
        assert len({tuple(m.data[:2]) for m in beats}) > 1  # random


@pytest.mark.limit(40)
def test_commands_to_a_silent_board_are_counted_as_refused(ros):
    with running(ros) as (probe, _):

        def refused(wheel):
            rows = probe.statuses(wheel)
            return int({v.key: v.value for v in rows[-1].values}["refused"]) if rows else 0

        settle(0.8)  # past heartbeat.timeout: no board has answered
        before = refused("fr")
        for _ in range(3):
            probe.command.publish(command(drive=(1, 2, 3, 4)))
            settle(0.1)
        wait_for(lambda: refused("fr") >= before + 3, 10.0, "commands to a silent board counted")
        wait_for(lambda: len(probe.sent(DRIVE)) >= 12, 10.0, "the commands still sent")


@pytest.mark.limit(30)
def test_a_layout_change_needs_only_parameters(ros):
    changes = {
        "motor.type": 12,
        "motor.length": 6,
        "motor.drive_quad.offset": 0,
        "motor.drive_quad.type": "int32",
        "motor.drive_quad.scale": 2.0,
        "motor.steer_quad.offset": 4,
        "motor.drive_current.offset": 4,
        "node_id.fr": 9,
    }
    with running(ros, **changes) as (probe, _):
        probe.feed("fr", 12, (100000).to_bytes(4, "little") + (7).to_bytes(2, "little"))
        (msg,) = probe.wait_for_messages("encoder_data_FR")
        assert (msg.drive_quad, msg.steer_quad, msg.drive_current) == (200000, 7, 7)
        probe.command.publish(command())
        wait_for(lambda: any(m.node_id == 9 for m in probe.sent(DRIVE)), 10.0, "node id 9")


@pytest.mark.limit(30)
def test_every_parameter_of_the_file_is_declared(ros):
    probe = Probe("parameter_probe")
    client = probe.create_client(ListParameters, "wheel/list_parameters")
    with ros.running(probe), NodeProcess(argv()):
        wait_for(client.service_is_ready, 15.0, "wheel/list_parameters")
        future = client.call_async(ListParameters.Request())
        wait_for(future.done, 10.0, "the parameter list")
        names = future.result().result.names

        class Declared:
            def get_parameters_by_prefix(self, prefix):
                return dict.fromkeys(names)

        params = yaml_parameters(CONFIG, "wheel")
        assert params
        assert unknown_parameters(Declared(), params) == []


@pytest.mark.limit(30)
@pytest.mark.parametrize(
    "name,value",
    [
        ("motor.steer_quad.type", "int12"),
        ("motor.drive_current.offset", 7),
        ("sensor.type", 0),  # the same as motor.type
        ("sensor_check.type", 10),  # the same as limit.type
        ("sensor.steer_mag.mask", 0),
        ("sensor_check_request.period", -1.0),
        ("heartbeat.period", 0.0),
        ("node_id.fr", 300),
    ],
)
def test_a_bad_parameter_stops_the_node(ros, name, value):
    with NodeProcess(argv(**{name: value})) as node:
        code = node.wait_exit(15.0)
        assert code not in (None, 0), node.output()
        assert name.split(".")[-1] in node.output(), node.output()
