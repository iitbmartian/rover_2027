"""Judge a snapshot of a running stack: nodes, topics, QoS, rates and the TF tree. No ROS here."""

import sys
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

# frames.py imports no ROS; its package does, so the module is imported on its own
sys.path.append(
    str(Path(__file__).resolve().parents[3] / "support/rover_test_utils/rover_test_utils")
)
from frames import tree_problems  # noqa: E402

SIDES = (("pub", "publisher", "publishers"), ("sub", "subscriber", "subscribers"))


@dataclass(frozen=True)
class Endpoint:
    topic: str
    node: str
    side: str  # pub or sub
    type: str
    qos: str  # "reliable, volatile"


class StackJudge:
    """The differences between what was seen and an ExpectedStack, as lines of text.

    Example:
        StackJudge(expected).nodes(["estop"])
    """

    def __init__(self, expected):
        self._expected = expected

    @staticmethod
    def connects(published, subscribed):
        """False when the subscriber asks for more than the publisher offers."""
        if "best effort" in published and "best effort" not in subscribed:
            return False
        return not ("transient local" in subscribed and "transient local" not in published)

    def nodes(self, names):
        seen = Counter(names)
        found = [f"node {n}: not in the graph" for n in self._expected.nodes if not seen[n]]
        found += [
            f"node {n}: {seen[n]} nodes with this name" for n in self._expected.nodes if seen[n] > 1
        ]
        return found

    def wiring(self, endpoints):
        found = []
        for topic in self._expected.topics:
            ends = [e for e in endpoints if e.topic == topic.name]
            found += self._presence(topic, ends)
            found += self._types_and_qos(topic, ends)
        return found

    def _presence(self, topic, ends):
        found = []
        for side, word, plural in SIDES:
            nodes = {e.node for e in ends if e.side == side}
            if not nodes and topic.one_sided != plural:
                found.append(f"{topic.name}: no {word}")
            found += [
                f"{topic.name}: {n} is not a {word}"
                for n in getattr(topic, plural)
                if n not in nodes
            ]
        return found

    def _types_and_qos(self, topic, ends):
        found = []
        types = sorted({e.type for e in ends})
        if types and types != [topic.type]:
            found.append(f"{topic.name}: types {types}, expected {topic.type}")
        publishers = [e for e in ends if e.side == "pub"]
        for out in publishers:
            if topic.qos and "transient local" in topic.qos and "transient local" not in out.qos:
                found.append(f"{topic.name}: {out.node} publishes without transient local")
            found += [
                f"{topic.name}: {out.node} cannot reach {e.node} (QoS)"
                for e in ends
                if e.side == "sub" and not self.connects(out.qos, e.qos)
            ]
        return found

    def rates(self, arrivals):
        """arrivals: topic name -> the times in s at which messages arrived."""
        found = []
        for spec in self._expected.rated:
            times = arrivals.get(spec.name, [])
            if len(times) < 2:
                found.append(f"{spec.name}: no data")
                continue
            if spec.hz is None:
                continue
            rate = self.rate(times)
            if not spec.hz[0] <= rate <= spec.hz[1]:
                found.append(f"{spec.name}: {rate:.1f} Hz, expected {spec.hz[0]} to {spec.hz[1]}")
        return found

    @staticmethod
    def rate(times):
        return (len(times) - 1) / (times[-1] - times[0])

    def frames(self, edges):
        """edges: (parent, child) of every transform seen."""
        root = self._expected.tf_root
        if root is None:
            return []
        if not edges:
            return [f"tf: no transform, expected a tree under {root}"]
        return [f"tf: {p}" for p in tree_problems(list(set(edges)), root)]
