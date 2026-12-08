"""The wheel_sensor node as a process, with frames published on can/rx. No bus needed."""

import signal
from contextlib import contextmanager
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import CanFrame, WheelEncoders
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
from wheel_frames import (
    CHECK,
    LIMIT,
    MOTOR,
    NODES,
    REPLY,
    SENSOR,
    frame,
    motor,
    sensor,
    sensor_check,
)

pytestmark = pytest.mark.ros

CONFIG = full(Path(get_package_share_directory("rover_sensors")) / "config" / "wheels.yaml")


def argv(**params):
    executable = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors"
    out = [str(executable / "wheel_sensor_node"), "--ros-args", "--params-file", str(CONFIG)]
    for name, value in params.items():
        out += ["-p", f"{name}:={value}"]
    return out


class Board(Probe):
    """The CAN driver's side of the node: publishes can/<w>/rx."""

    def __init__(self):
        super().__init__("wheel_probe")
        self.rx_pub = {w: self.create_publisher(CanFrame, f"can/{w}/rx", 1000) for w in NODES}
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
            and all(
                self.count_publishers(f"{base}{w}")
                for w in NODES
                for base in ("sensor_check_", "ls_")
            )
            and all(self.count_publishers(f"encoder_data_{w.upper()}") for w in NODES)
        )

    def statuses(self, wheel):
        return [
            s
            for m in self.messages("diagnostics")
            for s in m.status
            if s.name == f"wheel_sensor: {wheel}"
        ]

    def values(self, wheel):
        rows = self.statuses(wheel)
        return {v.key: v.value for v in rows[-1].values} if rows else {}


@contextmanager
def running(ros, **params):
    probe = Board()
    with ros.running(probe), NodeProcess(argv(**params)) as node:
        wait_for(probe.ready, 15.0, "the wheel sensor node")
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
def test_the_sensor_check_reply_is_the_health(ros):
    with running(ros) as (probe, _):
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
            values = probe.values("fr")
            return (
                values.get("i2c_errors") == "9"
                and values.get("magnet_detected") == "false"
                and probe.statuses("fr")[-1].message == "steering sensor fault"
                and probe.statuses("fr")[-1].level == DiagnosticStatus.WARN
            )

        wait_for(reported, 10.0, "the sensor check in diagnostics")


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
        for kind, data in ((MOTOR, bytes(7)), (SENSOR, bytes(3)), (LIMIT, bytes(1))):
            probe.feed("fl", kind, data)
        probe.feed("fl", 4, bytes(1))  # a type nobody reads, not counted
        probe.feed("fl", REPLY, bytes(2))  # the heartbeat reply is can_manager's, not counted
        probe.feed("fl", MOTOR, motor(5, 6))
        probe.wait_for_messages("encoder_data_FL")
        wait_for(lambda: probe.values("fl").get("ignored") == "3", 10.0, "three short frames")
        assert probe.values("fl") == {"board": "fl", "decoded": "1", "ignored": "3", "refused": "0"}
        # a board nothing is heard of is not judged here
        wait_for(lambda: probe.statuses("br"), 5.0, "br in diagnostics")
        assert probe.statuses("br")[-1].level == DiagnosticStatus.OK
        settle(0.2)
        assert probe.count("encoder_data_FL") == 1
        assert probe.count("ls_fl") == 0 and probe.count("sensor_check_fl") == 0
        assert node.alive(), node.output()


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
    }
    with running(ros, **changes) as (probe, _):
        probe.feed("fr", 12, (100000).to_bytes(4, "little") + (7).to_bytes(2, "little"))
        (msg,) = probe.wait_for_messages("encoder_data_FR")
        assert (msg.drive_quad, msg.steer_quad, msg.drive_current) == (200000, 7, 7)


@pytest.mark.limit(30)
def test_every_parameter_of_the_file_is_declared(ros):
    probe = Probe("parameter_probe")
    client = probe.create_client(ListParameters, "wheel_sensor/list_parameters")
    with ros.running(probe), NodeProcess(argv()):
        wait_for(client.service_is_ready, 15.0, "wheel_sensor/list_parameters")
        future = client.call_async(ListParameters.Request())
        wait_for(future.done, 10.0, "the parameter list")
        names = future.result().result.names

        class Declared:
            def get_parameters_by_prefix(self, prefix):
                return dict.fromkeys(names)

        params = yaml_parameters(CONFIG, "wheel_sensor")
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
        ("diagnostics_rate", 0.0),
        ("node_id.fr", 300),
    ],
)
def test_a_bad_parameter_stops_the_node(ros, name, value):
    with NodeProcess(argv(**{name: value})) as node:
        code = node.wait_exit(15.0)
        assert code not in (None, 0), node.output()
        assert name.split(".")[-1] in node.output(), node.output()
