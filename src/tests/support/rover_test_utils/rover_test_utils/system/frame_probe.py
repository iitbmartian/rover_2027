"""Check the TF tree of a launched system and the frame names in its data."""

import time
from collections import defaultdict
from dataclasses import dataclass, replace

import rclpy
from rosidl_runtime_py.utilities import get_message

from rover_test_utils.frames import tree_problems
from rover_test_utils.system.tf_taker import TfTaker

POLL = 0.02  # s
UNKNOWN = "an unknown node"
STALE_SHARE = 0.5  # of the time watched, a moving frame may be older than its max_age


@dataclass(frozen=True)
class Seen:
    """One received transform. stamp and received are in s."""

    child: str
    parent: str
    node: str
    static: bool
    stamp: float
    received: float
    pose: tuple


class TransformRules:
    """The transforms of a run against what the target publishes (child -> Frame)."""

    def __init__(self, expected, future_tolerance):
        self._expected = expected
        self._tolerance = future_tolerance

    def problems(self, seen, publishers, now, since=None):
        """publishers: the nodes with a publisher on tf or tf_static. now: end of the run, s.
        since: when the system had settled, s; the age of the frames is judged from then on.
        """
        children = defaultdict(list)
        for one in seen:
            children[one.child].append(one)
        found = self._publisher_problems(publishers)
        for child, frame in self._expected.items():
            if child not in children:
                owners = " or ".join(frame.owners)
                found.append(f"frame {child}: missing, expected under {frame.parent} from {owners}")
        for child, samples in sorted(children.items()):
            found += self._child_problems(child, samples, now, since)
        edges = sorted({(one.parent, one.child) for one in seen})
        found += [f"disconnected: {p}" for p in tree_problems(edges)] if edges else []
        return found

    def _publisher_problems(self, publishers):
        owners = {node for frame in self._expected.values() for node in frame.owners}
        found = [
            f"tf: {node} publishes tf and owns no expected frame"
            for node in sorted(publishers - owners)
        ]
        silent = {
            " or ".join(f.owners) for f in self._expected.values() if not publishers & set(f.owners)
        }
        return found + [f"tf: {node} does not publish" for node in sorted(silent)]

    def _child_problems(self, child, samples, now, since):
        nodes = sorted({one.node for one in samples})
        parents = sorted({one.parent for one in samples})
        by = f"published by {', '.join(nodes)}"
        where = f"(parent {', '.join(parents)}, {by})"
        frame = self._expected.get(child)
        if frame is None:
            return [f"frame {child}: not expected {where}"]
        found = []
        if len(nodes) > 1:
            found.append(f"frame {child}: published by two nodes: {', '.join(nodes)} {where}")
        elif nodes[0] not in frame.owners:
            found.append(f"frame {child}: {by}, expected {' or '.join(frame.owners)} {where}")
        if len(parents) > 1:
            found.append(f"frame {child}: parent changes between {' and '.join(parents)} ({by})")
        elif parents[0] != frame.parent:
            found.append(f"frame {child}: parent {parents[0]}, expected {frame.parent} ({by})")
        times = self._time_problems(frame, samples, now, since)
        return found + [f"frame {child}: {problem} {where}" for problem in times]

    def _time_problems(self, frame, samples, now, since):
        found = []
        wrong = [one for one in samples if one.static != (frame.kind == "static")]
        if wrong:
            topic, right = ("/tf_static", "/tf") if wrong[0].static else ("/tf", "/tf_static")
            found.append(f"on {topic}, expected {frame.kind} on {right}")
        ahead = max(one.stamp - one.received for one in samples)
        if ahead > self._tolerance:
            found.append(f"stamp {ahead:.2f} s in the future")
        if frame.kind == "static":
            if len({tuple(round(v, 6) for v in one.pose) for one in samples}) > 1:
                found.append("static but moves")
            return found
        share, oldest = self._stale(samples, frame.max_age, now, since)
        if share > STALE_SHARE:
            found.append(
                f"stale for {100 * share:.0f}% of the time, up to {oldest:.2f} s old, "
                f"allowed {frame.max_age}"
            )
        return found

    @staticmethod
    def _stale(samples, max_age, now, since):
        """(share of the time from since to now in which the newest transform was older than
        max_age, the oldest it got in s). One pause of a busy machine is a small share; a frame
        that stops, comes late or comes rarely is a large one."""
        ordered = sorted(samples, key=lambda one: one.received)
        since = ordered[0].received if since is None else max(since, ordered[0].received)
        if now <= since:
            since = now - 1e-3  # one instant: the share is 0 or 1
        stale = oldest = 0.0
        newest = -float("inf")
        for number, one in enumerate(ordered):
            newest = max(newest, one.stamp)
            begin = max(one.received, since)
            end = ordered[number + 1].received if number + 1 < len(ordered) else now
            end = min(end, now)
            if end <= begin:
                continue
            stale += max(0.0, end - max(begin, newest + max_age))
            oldest = max(oldest, end - newest)
        return stale / (now - since), oldest


def message_problems(entries, messages):
    """entries: {topic, frame, child}, messages: topic -> (frame, child) of its data."""
    found = []
    for entry in entries:
        want = (entry["frame"], entry["child"])
        got = messages.get(entry["topic"])
        if got != want:
            found.append(f"{entry['topic']}: frames are {got}, expected {want}")
    return found


class FrameProbe:
    """Listens to tf, tf_static and the topics whose frames the expectations name."""

    def __init__(self, node, expected, types, tree):
        """types: topic -> message type name. tree: the FrameTree of frames.yaml."""
        self._observer = node
        self._expected = expected
        self._frames = tree.target(expected.frames.target)
        self._rules = TransformRules(self._frames, tree.future_tolerance)
        self._messages = {}
        self._names = {}  # publisher gid -> node
        self._seen = []  # (Seen without its node, gid)
        for entry in expected.frames.messages:
            topic = entry["topic"]
            node.create_subscription(
                get_message(types[topic]),
                topic,
                lambda msg, name=topic: self._on_data(name, msg),
                10,
            )

    def _on_data(self, topic, msg):
        self._messages[topic] = (msg.header.frame_id, getattr(msg, "child_frame_id", ""))

    def _read_publishers(self, listener):
        names = set()
        for topic in ("/tf", "/tf_static"):
            for info in listener.get_publishers_info_by_topic(topic):
                self._names[bytes(info.endpoint_gid)] = info.node_name
                names.add(info.node_name)
        return names

    def _take(self, taker):
        for static, msg, gid, received in taker.take():
            for t in msg.transforms:
                p, q = t.transform.translation, t.transform.rotation
                stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
                pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
                one = Seen(t.child_frame_id, t.header.frame_id, "", static, stamp, received, pose)
                self._seen.append((one, gid))

    def _complete(self):
        up = set(self._observer.get_node_names())
        children = {one.child for one, _ in self._seen}
        nodes = {node.name for node in self._expected.nodes}
        return nodes <= up and set(self._frames) <= children

    def _now(self):
        return self._observer.get_clock().now().nanoseconds * 1e-9

    def problems(self):
        """Waits for the nodes and frames, then listens for the settle time and judges."""
        listener = rclpy.create_node("system_tf_listener", context=self._observer.context)
        taker = TfTaker(listener)
        try:
            end = time.monotonic() + self._expected.timeouts.startup
            settled = since = None
            publishers = set()
            while settled is None or time.monotonic() < settled:
                publishers |= self._read_publishers(listener)
                self._take(taker)
                if settled is None and (self._complete() or time.monotonic() > end):
                    settled = time.monotonic() + self._expected.timeouts.settle
                    since = self._now()
                time.sleep(POLL)
            publishers = self._read_publishers(listener)
            self._take(taker)
            now = self._now()
        finally:
            taker.close()
            listener.destroy_node()
        seen = [replace(one, node=self._names.get(gid, UNKNOWN)) for one, gid in self._seen]
        return self._rules.problems(seen, publishers, now, since) + message_problems(
            self._expected.frames.messages, self._messages
        )
