"""What a target's running stack must look like, read from live_stack.yaml."""

from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class Topic:
    key: str
    name: str
    type: str
    publishers: tuple
    subscribers: tuple
    qos: str | None = None
    one_sided: str | None = None


@dataclass(frozen=True)
class RatedTopic:
    key: str
    name: str
    type: str
    hz: tuple | None  # (min, max), None: not known, any data passes


@dataclass(frozen=True)
class ExpectedStack:
    """One target of live_stack.yaml.

    Example:
        ExpectedStack.load("live_stack.yaml", "mock").nodes
    """

    target: str
    nodes: tuple
    topics: tuple
    rated: tuple
    services: dict
    tf_root: str | None
    hardware: bool
    wheels: tuple
    drive_joint: str
    drive: dict
    teleop: dict

    @classmethod
    def load(cls, path, target):
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        if target not in data["targets"]:
            raise ValueError(f"no target {target}: {', '.join(data['targets'])}")
        spec = data["targets"][target]
        topics = {k: cls._topic(k, v, spec) for k, v in data["topics"].items()}
        rated = tuple(
            RatedTopic(k, topics[k].name, topics[k].type, None if hz is None else tuple(hz))
            for k, hz in spec["rates"].items()
        )
        return cls(
            target=target,
            nodes=tuple(spec["nodes"]),
            topics=tuple(topics.values()),
            rated=rated,
            services=data["services"],
            tf_root=spec["tf_root"],
            hardware=spec.get("hardware", False),
            wheels=tuple(data["wheels"]),
            drive_joint=data["drive_joint"],
            drive=data["drive"],
            teleop=data["teleop"],
        )

    @staticmethod
    def _topic(key, entry, spec):
        sides = {
            side: tuple(n.format(sink=spec["sink"], source=spec["source"]) for n in entry[side])
            for side in ("publishers", "subscribers")
        }
        return Topic(key, **{**entry, **sides})

    def topic(self, key):
        return next(t for t in self.topics if t.key == key)
