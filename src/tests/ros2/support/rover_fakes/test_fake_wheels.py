"""The fake wheels node: one state and one duty topic per wheel, and a restarted board reported as
the wheel sensor nodes do: not READY."""

import pytest
from rover_configs import ConfigFiles
from rover_fakes.wheels.fake_wheels_node import FakeWheelsNode
from rover_msgs.msg import WheelBoardState
from rover_test_utils import file_overrides
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.ros


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


WHEELS = ("fr", "fl", "br", "bl")
NAMES = ConfigFiles().path("can/names.yaml")


def fake_wheels(**values):
    """The fake wheels node with its names from configs/can/names.yaml, then values."""
    return FakeWheelsNode(parameter_overrides=file_overrides("fake_wheels", NAMES, **values))


def sinks(node):
    node.state_pubs = {w: Sink() for w in node.state_pubs}


def ready(node):
    sinks(node)
    node.publish_states()
    return {
        m.wheel: bool(m.flags & WheelBoardState.READY)
        for sink in node.state_pubs.values()
        for m in sink.msgs
    }


def test_each_wheel_has_its_own_state_and_duty_topic(ros):
    node = fake_wheels()
    try:
        topics = {w: p.topic_name for w, p in node.state_pubs.items()}
        assert topics == {w: f"/hw/drive/{w}/wheel_state" for w in WHEELS}
        subscribed = {
            name
            for name, _ in node.get_subscriber_names_and_types_by_node(
                node.get_name(), node.get_namespace()
            )
        }
        assert {f"/hw/drive/{w}/duty" for w in WHEELS} <= subscribed
        sinks(node)
        node.publish_states()
        assert {w: [m.wheel for m in s.msgs] for w, s in node.state_pubs.items()} == {
            w: [w] for w in WHEELS
        }
    finally:
        node.destroy_node()


def test_a_duty_reaches_only_the_board_of_its_topic(ros):
    node = fake_wheels()
    try:
        before = {w: b.sequence for w, b in node.boards.items()}
        node.on_duty("br", JointState(name=["br_drive", "br_steer"], effort=[0.5, 0.0]))
        changed = {w for w, b in node.boards.items() if b.sequence != before[w]}
        assert changed == {"br"}
    finally:
        node.destroy_node()


def test_a_missing_name_is_refused_and_names_the_file(ros):
    with pytest.raises(ValueError, match=r"configs/can/names\.yaml"):
        FakeWheelsNode()


def test_a_topic_without_the_wheel_is_refused(ros):
    with pytest.raises(ValueError, match="duty_topic"):
        fake_wheels(duty_topic="hw/drive/duty")


def test_a_rebooted_board_is_not_ready_until_a_while_after_its_reply(ros):
    node = fake_wheels()
    try:
        node.now = 100.0
        node._seconds = lambda: node.now
        for board in node.boards.values():
            board.reboot()
        node.publish_health()
        node.now = 101.1
        assert ready(node) == dict.fromkeys(("fl", "fr", "bl", "br"), True)
        node.boards["fl"].reboot()
        assert ready(node) == {"fl": False, "fr": True, "bl": True, "br": True}
        node.publish_health()  # the first reply after the boot
        node.now = 102.0
        assert not ready(node)["fl"]
        node.now = 102.2
        assert ready(node)["fl"]
    finally:
        node.destroy_node()
