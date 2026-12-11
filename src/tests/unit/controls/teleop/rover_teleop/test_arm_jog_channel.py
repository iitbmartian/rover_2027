"""ArmJogChannel: the arm intent on arm/jog, kept in range, then a few zeros and quiet."""

import math

import pytest
from rclpy.time import Time
from rover_teleop.channels.arm_jog_channel import ArmJogChannel

pytestmark = pytest.mark.unit

AXES = ("base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper", "gripper_servo")


class FakeClock:
    def now(self):
        return Time(seconds=12, nanoseconds=5)


class FakeNode:
    """Keeps what is published on each topic, with the clock at 12 s."""

    def __init__(self):
        self.published = {}

    def get_clock(self):
        return FakeClock()

    def create_publisher(self, message, topic, qos):
        node = self

        class Publisher:
            def publish(self, msg):
                assert isinstance(msg, message)
                node.published.setdefault(topic, []).append(msg)

        return Publisher()


def channel(idle_zeros=2):
    node = FakeNode()
    return node, ArmJogChannel(node, "arm/jog", idle_zeros)


def values(msg):
    return {axis: getattr(msg, axis) for axis in AXES}


def test_a_deflection_goes_on_its_field_stamped_and_the_rest_stay_zero():
    node, jog = channel()
    jog.send({"wrist_roll": 1.0, "base": -0.5}, engaged=True, brake=False)
    [msg] = node.published["arm/jog"]
    assert values(msg) == {**dict.fromkeys(AXES, 0.0), "wrist_roll": 1.0, "base": -0.5}
    assert not msg.brake
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 5)


def test_each_axis_is_kept_in_range_and_not_a_number_is_zero():
    node, jog = channel()
    jog.send({"shoulder": 3.0, "elbow": -2.0, "gripper": math.nan}, engaged=True, brake=False)
    msg = node.published["arm/jog"][-1]
    assert (msg.shoulder, msg.elbow, msg.gripper) == (1.0, -1.0, 0.0)


def test_an_integer_deflection_is_sent_as_a_float():
    node, jog = channel()
    jog.send({"base": 1}, engaged=True, brake=False)
    assert node.published["arm/jog"][-1].base == 1.0


def test_an_axis_the_message_lacks_is_refused_by_name():
    _, jog = channel()
    with pytest.raises(ValueError, match="wrist_l"):
        jog.send({"wrist_l": 1.0}, engaged=True, brake=False)


def test_the_brake_flag_is_carried():
    node, jog = channel()
    jog.send({}, engaged=False, brake=True)
    assert node.published["arm/jog"][-1].brake


def test_idle_sends_the_idle_zeros_and_then_nothing_until_it_moves_again():
    node, jog = channel(idle_zeros=2)
    jog.send({"base": 1.0}, engaged=True, brake=False)
    for _ in range(5):
        jog.send({}, engaged=False, brake=True)
    assert len(node.published["arm/jog"]) == 3
    assert values(node.published["arm/jog"][-1]) == dict.fromkeys(AXES, 0.0)
    jog.send({"base": 0.2}, engaged=False, brake=False)
    assert len(node.published["arm/jog"]) == 4


def test_engaged_and_still_keeps_sending():
    node, jog = channel(idle_zeros=1)
    for _ in range(4):
        jog.send({}, engaged=True, brake=False)
    assert len(node.published["arm/jog"]) == 4


def test_stop_sends_one_zero_only_after_something_was_sent():
    node, jog = channel()
    jog.stop()
    assert "arm/jog" not in node.published
    jog.send({"elbow": 0.5}, engaged=True, brake=False)
    jog.stop()
    last = node.published["arm/jog"][-1]
    assert len(node.published["arm/jog"]) == 2
    assert values(last) == dict.fromkeys(AXES, 0.0) and last.brake  # the stop ramp, as a let go


def test_rest_again_sends_the_idle_zeros_again_once_the_axes_are_at_rest():
    node, jog = channel(idle_zeros=2)
    jog.send({"base": 1.0}, engaged=True, brake=False)
    for _ in range(5):
        jog.send({}, engaged=False, brake=True)
    assert len(node.published["arm/jog"]) == 3  # the idle stream has ended
    jog.rest_again()  # an e-stop release or an arm mode change
    for _ in range(5):
        jog.send({}, engaged=False, brake=True)
    assert len(node.published["arm/jog"]) == 5
    assert values(node.published["arm/jog"][-1]) == dict.fromkeys(AXES, 0.0)


def test_rest_again_sends_no_zero_while_an_axis_is_held():
    node, jog = channel(idle_zeros=2)
    jog.rest_again()
    for _ in range(3):
        jog.send({"shoulder": 0.5}, engaged=True, brake=False)
    assert [m.shoulder for m in node.published["arm/jog"]] == [0.5, 0.5, 0.5]
