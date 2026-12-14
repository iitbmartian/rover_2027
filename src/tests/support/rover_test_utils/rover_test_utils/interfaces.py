"""The one list of interface names, src/tests/ros2/system/interfaces.yaml.

This file imports no ROS, so the lint rule uses it too.
"""

from pathlib import Path

import yaml

try:  # installed with the package, or found by path in the lint rules
    from rover_test_utils.name_pattern import NamePattern
except ImportError:
    from name_pattern import NamePattern


class InterfaceList:
    """Judges names against the list.

    Example:
        names = InterfaceList.load("src/tests/ros2/system/interfaces.yaml")
        names.name_problems("safety/brake", "std_msgs/msg/Bool")
    """

    def __init__(self, data):
        self._data = data

    @classmethod
    def load(cls, path):
        return cls(yaml.safe_load(Path(path).read_text(encoding="utf-8")))

    @property
    def every_target(self):
        return list(self._data["every_target"])

    def publishers(self, topic):
        """The node names that may publish a listed topic."""
        found = []
        for node in self._data["topics"][topic]["publishers"]:
            found += self._data.get(node, [node])  # a group name, or the node itself
        return set(found)

    def name_problems(self, name, kind=None):
        """What is wrong with one topic or service name and its type, empty for a fine one."""
        name = name.lstrip("/")
        if NamePattern.is_pattern(name):
            return self._pattern_problems(name, kind)
        listed = self._data["topics"].get(name) or self._data["services"].get(name)
        if listed:
            if kind and kind != listed["type"]:
                return [f"{name}: type {kind}, the list says {listed['type']}"]
            return []
        if name.startswith(tuple(self._data["prefixes"])) and name not in self._data["internal"]:
            return [f"{name}: not in the list of interface names"]
        return []

    def _pattern_problems(self, name, kind):
        """A pattern under a listed prefix must match a listed name of the same type."""
        if not name.startswith(tuple(self._data["prefixes"])):
            return []  # outside the prefixes, as an exact name is
        pattern = NamePattern(name)
        listed = {**self._data["topics"], **self._data["services"]}
        found = {n: e["type"] for n, e in listed.items() if pattern.matches(n)}
        if not found:
            return [f"{name}: matches no name of the list"]
        if kind and kind not in found.values():
            return [f"{name}: type {kind}, the names it matches have {sorted(set(found.values()))}"]
        return []

    def graph_problems(self, endpoints):
        """endpoints: (topic, node, side, type) of a running drive stack, side as in GraphProbe."""
        found = set()
        published, present = {}, set()
        for topic, node, side, kind in endpoints:
            name = topic.lstrip("/")
            present.add(name)
            found.update(self.name_problems(name, kind))
            if side == "publishers" and name in self._data["topics"]:
                published.setdefault(name, set()).add(node)
        for name, nodes in published.items():
            for node in sorted(nodes - self.publishers(name)):
                found.add(f"{name}: {node} may not publish it")
        found.update(f"{n}: not in the graph" for n in self.every_target if n not in present)
        for name, entry in self._data["topics"].items():
            for node in entry.get("required", []):
                if node not in published.get(name, set()):
                    found.add(f"{name}: {node} does not publish it")
        return sorted(found)
