"""FrameProbe on real publishers: it passes a sound tree and names each deliberate break."""

from types import SimpleNamespace

import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_test_utils.frames import FrameTree
from rover_test_utils.system.frame_probe import FrameProbe
from tf2_msgs.msg import TFMessage

pytestmark = pytest.mark.ros

TREE = FrameTree(
    {
        "future_tolerance": 0.1,
        "other_names": {},
        "frames": {
            "base": {"parent": "odom", "owner": "driver", "kind": "moving", "max_age": 0.5},
            "lidar": {"parent": "base", "owner": "model", "kind": "static", "max_age": None},
        },
        "targets": {"fake": {"frames": {"base": {}, "lidar": {}}}},
    }
)


class Sender(Node):
    """Publishes one transform: once if static (again when it moves), else at 20 Hz."""

    def __init__(self, name, parent, child, static=False, offset=0.0, moves=False):
        super().__init__(name)
        self._edge = (parent, child)
        self._offset = Duration(nanoseconds=int(abs(offset) * 1e9))
        self._late = offset < 0
        self._moves = moves
        self._x = 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        topic, qos = ("/tf_static", latched) if static else ("/tf", 100)
        self._publisher = self.create_publisher(TFMessage, topic, qos)
        if static:
            self._send()
        if moves or not static:
            self.create_timer(0.05, self._send)

    def _send(self):
        now = self.get_clock().now()
        msg = TransformStamped()
        msg.header.stamp = (now - self._offset if self._late else now + self._offset).to_msg()
        msg.header.frame_id, msg.child_frame_id = self._edge
        msg.transform.translation.x = self._x
        self._x += 0.01 if self._moves else 0.0
        self._publisher.publish(TFMessage(transforms=[msg]))


def driver(parent="odom", **options):
    return ("driver", parent, "base", options)


def model(parent="base", **options):
    return ("model", parent, "lidar", {"static": True, **options})


def judge(ros, senders):
    expected = SimpleNamespace(
        frames=SimpleNamespace(target="fake", messages=[]),
        timeouts=SimpleNamespace(startup=3.0, settle=1.0),
        nodes=[SimpleNamespace(name=name) for name in {s[0] for s in senders}],
    )
    nodes = [Sender(name, parent, child, **options) for name, parent, child, options in senders]
    observer = Node("observer")
    with ros.running(observer, *nodes):
        return "\n".join(FrameProbe(observer, expected, {}, TREE).problems())


def test_a_sound_tree_passes(ros):
    assert judge(ros, [driver(), model()]) == ""


@pytest.mark.parametrize(
    "senders,words",
    [
        ([model()], ["frame base: missing", "odom", "driver"]),
        ([driver(), model(parent="mast")], ["disconnected", "lidar: parent mast", "model"]),
        (
            [driver(), model(), ("other", "odom", "base", {})],
            ["base: published by two nodes: driver, other", "parent odom"],
        ),
        ([driver(parent="map"), model()], ["base: parent map, expected odom", "driver"]),
        (
            [driver(), ("driver2", "map", "base", {}), model()],
            ["base: parent changes between map and odom", "driver2"],
        ),
        ([driver(offset=-2.0), model()], ["base: stale", "parent odom", "driver"]),
        ([driver(offset=2.0), model()], ["base: stamp 2.00 s in the future", "driver"]),
        ([driver(), model(moves=True)], ["lidar: static but moves", "parent base", "model"]),
    ],
)
def test_a_break_is_named(ros, senders, words):
    found = judge(ros, senders)
    assert [word for word in words if word not in found] == [], found
