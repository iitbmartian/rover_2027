"""A wheel board's sensor node (fr_sensor ...) as a process, with frames published on
can/<wheel>/rx. No bus needed."""

import math
from contextlib import contextmanager

import pytest
from board_node import BoardNode
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import GetParameters
from rover_msgs.msg import CanFrame, WheelBoardState, WheelLimitEvent
from rover_test_utils import NodeProcess, Probe, wait_for
from wheel_frames import LIMIT, NODES, REPLY, SENSORS, UNKNOWN, frame, reply, sensors

pytestmark = pytest.mark.ros


def state_topic(wheel):
    return f"hw/drive/{wheel}/wheel_state"


def limit_topic(wheel):
    return f"hw/drive/{wheel}/limit"


class Bus(Probe):
    """The CAN driver's side of the wheel nodes, and the readers of their topics."""

    def __init__(self, wheels):
        super().__init__("wheel_probe")
        self.wheels = wheels
        self.rx_pub = {w: self.create_publisher(CanFrame, f"can/{w}/rx", 100) for w in NODES}
        for wheel in NODES:
            self.listen(state_topic(wheel), WheelBoardState, 100)
            self.listen(limit_topic(wheel), WheelLimitEvent, 100)
        self.listen("diagnostics", DiagnosticArray, 100)

    def feed(self, wheel, kind, data, **kwargs):
        self.rx_pub[wheel].publish(frame(kind, data, NODES[wheel], **kwargs))

    def ready(self):
        return all(
            self.rx_pub[w].get_subscription_count() and self.count_publishers(state_topic(w))
            for w in self.wheels
        )

    def wait_ready(self, timeout, what):
        """Block until the sensor nodes are up and matched with this probe in both directions.

        The graph shows a node's publisher before the node has taken in this probe's listener, and
        a state published unmatched is lost. A node answers a request of this probe only after it
        has taken in the endpoints the probe made before it, the listeners among them.
        """
        wait_for(self.ready, timeout, what)
        for wheel in self.wheels:
            service = f"/{wheel}_sensor/get_parameters"
            self.call(GetParameters, service, GetParameters.Request(), timeout)

    def state(self, wheel, data, **kwargs):
        before = self.count(state_topic(wheel))
        self.feed(wheel, SENSORS, data, **kwargs)
        wait_for(lambda: self.count(state_topic(wheel)) > before, 10.0, "a wheel state")
        return self.messages(state_topic(wheel))[-1]


@contextmanager
def running(ros, wheel, **params):
    probe = Bus((wheel,))
    with ros.running(probe), BoardNode(wheel, **params).process():
        probe.wait_ready(15.0, f"the sensor node of {wheel}")
        yield probe


@pytest.mark.limit(40)
def test_one_state_per_sensor_frame_with_its_stamp_and_flags(ros):
    with running(ros, "fl") as probe:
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
    with running(ros, "fr", config_hash=1234) as probe:
        probe.feed("fr", REPLY, reply(5, config_hash=1))
        assert probe.state("fr", sensors()).flags == 0
        probe.feed("fr", REPLY, reply(5, config_hash=1234))
        assert probe.state("fr", sensors()).flags == WheelBoardState.READY


@pytest.mark.limit(40)
def test_a_limit_frame_is_an_event_and_stays_in_the_flags(ros):
    with running(ros, "br") as probe:
        probe.feed("br", LIMIT, bytes([0, 1]))
        event = probe.wait_for_messages(limit_topic("br"))[-1]
        assert (event.wheel, event.left, event.right) == ("br", False, True)
        assert probe.state("br", sensors()).flags == WheelBoardState.LIMIT_RIGHT


@pytest.mark.limit(40)
def test_a_short_frame_is_not_published(ros):
    with running(ros, "fr") as probe:
        probe.feed("fr", SENSORS, bytes(7))
        probe.state("fr", sensors())
        assert probe.count(state_topic("fr")) == 1


@pytest.mark.limit(30)
@pytest.mark.parametrize(
    "name,value,word",
    [
        ("sensors.type", 10, "type"),
        ("limit.left.offset", 7, "offset"),
        ("config_hash.fr", 5, "config_hash.fr is gone"),
    ],
)
def test_a_bad_parameter_stops_the_node(ros, name, value, word):
    with NodeProcess(BoardNode("fr").argv(**{name: value})) as node:
        assert node.wait_exit(15.0) not in (None, 0), node.output()
        assert word in node.output(), node.output()
