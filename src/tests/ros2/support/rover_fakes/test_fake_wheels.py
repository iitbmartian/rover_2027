"""The fake wheels node reports a restarted board as wheel_sensor does: not READY."""

import pytest
from rover_fakes.wheels.fake_wheels_node import FakeWheelsNode
from rover_msgs.msg import WheelBoardState

pytestmark = pytest.mark.ros


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def ready(node):
    node.state_pub.msgs.clear()
    node.publish_states()
    return {m.wheel: bool(m.flags & WheelBoardState.READY) for m in node.state_pub.msgs}


def test_a_rebooted_board_is_not_ready_until_a_while_after_its_reply(ros):
    node = FakeWheelsNode()
    try:
        node.state_pub, node.now = Sink(), 100.0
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
