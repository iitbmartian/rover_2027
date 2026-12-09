"""The wheel_sensor node as a process, with frames published on can/rx. No bus needed."""

import math
from contextlib import contextmanager
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from diagnostic_msgs.msg import DiagnosticArray
from rover_msgs.msg import CanFrame, WheelBoardState, WheelLimitEvent
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from wheel_frames import LIMIT, NODES, REPLY, SENSORS, UNKNOWN, frame, reply, sensors

pytestmark = pytest.mark.ros

CONFIG = full(Path(get_package_share_directory("rover_sensors")) / "config" / "wheels.yaml")


def argv(**params):
    executable = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors"
    out = [str(executable / "wheel_sensor_node"), "--ros-args", "--params-file", str(CONFIG)]
    for name, value in params.items():
        out += ["-p", f"{name}:={value}"]
    return out


class Bus(Probe):
    """The CAN driver's side of the node."""

    def __init__(self):
        super().__init__("wheel_probe")
        self.rx_pub = {w: self.create_publisher(CanFrame, f"can/{w}/rx", 100) for w in NODES}
        self.listen("hw/drive/wheel_state", WheelBoardState, 100)
        self.listen("hw/drive/limit", WheelLimitEvent, 100)
        self.listen("diagnostics", DiagnosticArray)

    def feed(self, wheel, kind, data, **kwargs):
        self.rx_pub[wheel].publish(frame(kind, data, NODES[wheel], **kwargs))

    def ready(self):
        return all(p.get_subscription_count() for p in self.rx_pub.values()) and (
            self.count_publishers("hw/drive/wheel_state")
        )

    def state(self, wheel, data, **kwargs):
        before = self.count("hw/drive/wheel_state")
        self.feed(wheel, SENSORS, data, **kwargs)
        wait_for(lambda: self.count("hw/drive/wheel_state") > before, 10.0, "a wheel state")
        return self.messages("hw/drive/wheel_state")[-1]


@contextmanager
def running(ros, **params):
    probe = Bus()
    with ros.running(probe), NodeProcess(argv(**params)):
        wait_for(probe.ready, 15.0, "the wheel sensor node")
        settle(0.3)
        yield probe


@pytest.mark.limit(40)
def test_one_state_per_sensor_frame_with_its_stamp_and_flags(ros):
    with running(ros) as probe:
        got = probe.state("fl", sensors(125, -50, 6700, 5000), stamp=(7, 3))
        assert (got.wheel, got.header.stamp.sec, got.header.stamp.nanosec) == ("fl", 7, 3)
        assert got.drive_current == pytest.approx(1.25)
        assert got.steer_current == pytest.approx(-0.5)
        assert (got.drive_velocity, got.steer_angle) == pytest.approx((6.7, 0.5))
        assert got.flags == 0  # no reply yet: not ready
        probe.feed("fl", REPLY, reply(5))
        got = probe.state("fl", sensors(velocity=UNKNOWN, angle=UNKNOWN))
        assert got.flags == WheelBoardState.READY
        assert math.isnan(got.drive_velocity) and math.isnan(got.steer_angle)
        probe.feed("fl", REPLY, reply(5, state=1))  # restarted
        assert probe.state("fl", sensors()).flags == 0


@pytest.mark.limit(40)
def test_a_board_flashed_with_other_values_is_not_ready(ros):
    with running(ros, **{"config_hash.fr": 1234}) as probe:
        probe.feed("fr", REPLY, reply(5, config_hash=1))
        assert probe.state("fr", sensors()).flags == 0
        probe.feed("fr", REPLY, reply(5, config_hash=1234))
        assert probe.state("fr", sensors()).flags == WheelBoardState.READY


@pytest.mark.limit(40)
def test_a_limit_frame_is_an_event_and_stays_in_the_flags(ros):
    with running(ros) as probe:
        probe.feed("br", LIMIT, bytes([0, 1]))
        event = probe.wait_for_messages("hw/drive/limit")[-1]
        assert (event.wheel, event.left, event.right) == ("br", False, True)
        assert probe.state("br", sensors()).flags == WheelBoardState.LIMIT_RIGHT


@pytest.mark.limit(40)
def test_a_short_frame_is_not_published(ros):
    with running(ros) as probe:
        probe.feed("fr", SENSORS, bytes(7))
        probe.state("fr", sensors())
        assert probe.count("hw/drive/wheel_state") == 1


@pytest.mark.limit(30)
@pytest.mark.parametrize("name,value", [("sensors.type", 10), ("limit.left.offset", 7)])
def test_a_bad_parameter_stops_the_node(ros, name, value):
    with NodeProcess(argv(**{name: value})) as node:
        assert node.wait_exit(15.0) not in (None, 0), node.output()
        assert name.split(".")[-1] in node.output(), node.output()
