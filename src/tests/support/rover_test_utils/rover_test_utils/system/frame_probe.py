"""Check the TF tree of a launched system and the frame names in its data."""

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage

from rover_test_utils.frames import tree_problems
from rover_test_utils.waiting import settle, wait_for

STATIC = QoSProfile(
    depth=100,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def frame_problems(expected, broadcasters, edges, messages):
    """expected is a Frames, edges (parent, child) pairs, messages topic -> (frame, child)."""
    wanted = {(e["parent"], e["child"]) for e in expected.edges}
    found = [f"tf {p} -> {c}: missing" for p, c in sorted(wanted - set(edges))]
    found += [f"tf {p} -> {c}: not expected" for p, c in sorted(set(edges) - wanted)]
    found += tree_problems(sorted(set(edges))) if edges else []
    extra = sorted(set(broadcasters) - set(expected.broadcasters))
    missing = sorted(set(expected.broadcasters) - set(broadcasters))
    found += [f"tf: {n} broadcasts, not an expected owner of any frame" for n in extra]
    found += [f"tf: {n} does not broadcast" for n in missing]
    for entry in expected.messages:
        want = (entry["frame"], entry["child"])
        got = messages.get(entry["topic"])
        if got != want:
            found.append(f"{entry['topic']}: frames are {got}, expected {want}")
    return found


class FrameProbe:
    """Listens to tf, tf_static and the topics whose frames the expectations name.

    A transform does not say who sent it, so ownership is checked by who publishes tf at all.
    """

    def __init__(self, node, expected, types):
        """types: topic -> message type name, for the topics of frames.messages."""
        self._node = node
        self._expected = expected
        self._edges = set()
        self._messages = {}
        node.create_subscription(TFMessage, "/tf", self._on_tf, 100)
        node.create_subscription(TFMessage, "/tf_static", self._on_tf, STATIC)
        for entry in expected.frames.messages:
            topic = entry["topic"]
            node.create_subscription(
                get_message(types[topic]),
                topic,
                lambda msg, name=topic: self._on_data(name, msg),
                10,
            )

    def _on_tf(self, msg):
        self._edges |= {(t.header.frame_id, t.child_frame_id) for t in msg.transforms}

    def _on_data(self, topic, msg):
        self._messages[topic] = (msg.header.frame_id, getattr(msg, "child_frame_id", ""))

    def _broadcasters(self):
        return {
            info.node_name
            for topic in ("/tf", "/tf_static")
            for info in self._node.get_publishers_info_by_topic(topic)
        }

    def problems(self):
        frames = self._expected.frames

        def judge():
            return frame_problems(frames, self._broadcasters(), self._edges, self._messages)

        try:
            wait_for(lambda: not judge(), self._expected.timeouts.startup, "the frames")
        except AssertionError:
            pass
        settle(self._expected.timeouts.settle)  # a stray transform may come late
        return judge()
