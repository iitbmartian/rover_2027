"""Check a frame tree: one parent per frame, no loops, everything reachable from one root.

FrameTree reads src/tests/ros2/frames.yaml. This file imports no ROS, so the lint rule uses it too.
"""

from dataclasses import dataclass
from pathlib import Path

import yaml


def tree_problems(edges, root=None):
    """edges is a list of (parent, child). Returns the problems found, empty for a sound tree."""
    problems = []
    parent = {}
    for p, c in edges:
        if c in parent and parent[c] != p:
            problems.append(f"{c} has two parents: {parent[c]} and {p}")
        parent[c] = p
    frames = {f for e in edges for f in e}
    for start in sorted(frames):
        seen, cur = set(), start
        while cur in parent:
            if cur in seen:
                problems.append(f"loop through {cur}")
                break
            seen.add(cur)
            cur = parent[cur]
    roots = sorted(f for f in frames if f not in parent)
    if root is not None and roots != [root]:
        problems.append(f"expected the single root {root}, found {roots}")
    elif root is None and len(roots) != 1:
        problems.append(f"expected one root, found {roots}")
    return sorted(set(problems))


KINDS = ("static", "moving")
MODELS = ("all", "static", "none")
MODEL_OWNER = "robot_state_publisher"  # frames it owns are the joints of the URDF


@dataclass(frozen=True)
class Frame:
    """The transform that ends in child."""

    child: str
    parent: str
    owners: tuple  # the nodes that may publish it, one at a time
    kind: str  # static or moving
    max_age: float | None  # s a moving frame may lag, null for a static one

    @classmethod
    def from_dict(cls, child, data):
        if set(data) != {"parent", "owner", "kind", "max_age"}:
            raise ValueError(f"frame {child}: needs parent, owner, kind and max_age, has {data}")
        owner = data["owner"]
        owners = tuple(owner) if isinstance(owner, list) else (owner,)
        moving = data["kind"] == "moving"
        if data["kind"] not in KINDS or moving != (data["max_age"] is not None):
            raise ValueError(f"frame {child}: kind is {KINDS}, max_age belongs to a moving one")
        return cls(child, data["parent"], owners, data["kind"], data["max_age"])


class UniqueKeys(yaml.SafeLoader):
    """A key written twice, such as a frame with two parents, is an error."""

    def construct_mapping(self, node, deep=False):
        keys = [self.construct_object(key, deep=deep) for key, _ in node.value]
        for key in keys:
            if keys.count(key) > 1:
                raise ValueError(f"{key} is written twice")
        return super().construct_mapping(node, deep)


class FrameTree:
    """The expected tree of frames.yaml and what each target publishes of it."""

    def __init__(self, data):
        keys = {"future_tolerance", "other_names", "frames", "targets"}
        if set(data) != keys:
            raise ValueError(f"frames.yaml needs {sorted(keys)}")
        self._data = data
        self._frames = {c: Frame.from_dict(c, v) for c, v in data["frames"].items()}
        for name in data["targets"]:
            self.target(name)

    @classmethod
    def load(cls, path):
        return cls(yaml.load(Path(path).read_text(encoding="utf-8"), Loader=UniqueKeys))

    @property
    def frames(self):
        return dict(self._frames)

    @property
    def targets(self):
        return list(self._data["targets"])

    @property
    def future_tolerance(self):
        return self._data["future_tolerance"]

    @property
    def names(self):
        """Every name a file may use: the frames, the roots and the listed other names."""
        parents = {frame.parent for frame in self._frames.values()}
        return set(self._frames) | parents | set(self._data["other_names"])

    def known_split(self, name):
        """Why the target's frames do not hang from one root yet, or None."""
        return self._data["targets"][name].get("known_split")

    def target(self, name):
        """child -> Frame of what the target publishes."""
        spec = self._data["targets"][name]
        model = spec.get("model", "none")
        if set(spec) - {"model", "frames", "known_split"} or model not in MODELS:
            raise ValueError(f"target {name}: takes model, one of {MODELS}, frames, known_split")
        found = {
            child: frame
            for child, frame in self._frames.items()
            if MODEL_OWNER in frame.owners and model in ("all", frame.kind)
        }
        for child, changes in (spec.get("frames") or {}).items():
            if child not in self._data["frames"]:
                raise ValueError(f"target {name}: {child} is not a frame of the tree")
            found[child] = Frame.from_dict(child, {**self._data["frames"][child], **changes})
        return found
