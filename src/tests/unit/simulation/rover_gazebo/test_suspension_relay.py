"""The simulator's suspension joints are passed on once for each state."""

import pytest
from rover_gazebo.drive.suspension_relay import SuspensionRelay
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.unit


class FakeNode:
    """Stands for the node: keeps what the relay publishes."""

    def __init__(self):
        self.topics, self.sent = [], []

    def create_publisher(self, _type, topic, _depth):
        self.topics.append(topic)
        return self

    def publish(self, msg):
        self.sent.append(msg)


def relay():
    node = FakeNode()
    return node, SuspensionRelay(node, ["FLS_joint", "FRS_joint"])


def test_only_the_suspension_joints_of_the_latest_state_go_out_once():
    node, suspension = relay()
    assert node.topics == ["mobility/suspension_states"]
    suspension.publish()  # nothing heard yet
    suspension.take(JointState(name=["FLS_joint"], position=[9.0]))
    msg = JointState(name=["FLE_joint", "FRS_joint", "FLS_joint"], position=[1.0, 0.2, 0.1])
    msg.velocity = [0.0, 0.5, 0.4]
    msg.header.stamp.sec = 7
    suspension.take(msg)
    suspension.publish()
    suspension.publish()
    (out,) = node.sent
    assert list(out.name) == ["FLS_joint", "FRS_joint"] and out.header.stamp.sec == 7
    assert list(out.position) == [0.1, 0.2] and list(out.velocity) == [0.4, 0.5]


def test_a_state_without_suspension_joints_sends_nothing_and_a_missing_speed_is_zero():
    node, suspension = relay()
    suspension.take(JointState(name=["FLE_joint"], position=[1.0]))
    suspension.publish()
    assert node.sent == []
    suspension.take(JointState(name=["FRS_joint"], position=[0.3]))
    suspension.publish()
    assert list(node.sent[0].velocity) == [0.0]
