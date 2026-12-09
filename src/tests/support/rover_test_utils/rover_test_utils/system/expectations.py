"""What a launched system must look like, read from expectations.yaml."""

from dataclasses import MISSING, dataclass, field, fields
from pathlib import Path

import yaml


class Record:
    """A frozen dataclass filled from a mapping that holds exactly its fields."""

    @classmethod
    def from_dict(cls, data):
        names = [f.name for f in fields(cls)]
        required = {f.name for f in fields(cls) if f.default is MISSING}
        missing = sorted(required - set(data))
        unknown = sorted(set(data) - set(names))
        if missing or unknown:
            raise ValueError(f"{cls.__name__}: missing {missing}, unknown {unknown} in {data}")
        return cls(**{n: cls.convert(n, data[n]) for n in names if n in data})

    @classmethod
    def convert(cls, name, value):
        return value


@dataclass(frozen=True)
class Launch(Record):
    """A launch file; `also` lists launch files started beside it, in order, for a system that
    several packages launch (a Launch of their own, without `also`)."""

    package: str
    file: str
    arguments: dict
    also: tuple = field(default=())

    @classmethod
    def convert(cls, name, value):
        return tuple(map(Launch.from_dict, value)) if name == "also" else value


@dataclass(frozen=True)
class Timeouts(Record):
    startup: float  # s for the whole graph to appear
    settle: float  # s for data and states to follow


@dataclass(frozen=True)
class Node(Record):
    name: str
    lifecycle: bool


@dataclass(frozen=True)
class Topic(Record):
    name: str
    type: str
    publishers: dict  # node -> qos of each of its publishers, "reliable, volatile"
    subscribers: dict


@dataclass(frozen=True)
class Served(Record):
    """A service or an action."""

    name: str
    type: str
    server: str
    clients: list


@dataclass(frozen=True)
class FlowTopic(Record):
    name: str
    type: str
    min_hz: float
    max_hz: float
    max_age: float | None  # s from the header stamp to arrival, null: no header
    # a message field that names the source, as wheel. Stamps are compared within each source, for a
    # topic that merges sources arriving in any order. Empty: the topic is one source
    per: str = field(default="")


@dataclass(frozen=True)
class Flow(Record):
    window: float  # s of data judged
    topics: tuple

    @classmethod
    def convert(cls, name, value):
        return tuple(map(FlowTopic.from_dict, value)) if name == "topics" else value


@dataclass(frozen=True)
class Frames(Record):
    target: str  # the target of src/tests/ros2/frames.yaml whose transforms are expected
    messages: list  # {topic, frame, child}: header.frame_id and child_frame_id of data


@dataclass(frozen=True)
class Expectations(Record):
    launch: Launch
    packages: list  # a change in one of these selects the suite
    timeouts: Timeouts
    nodes: tuple
    topics: tuple
    outside_inputs: dict  # topic -> who publishes it from outside the launch
    services: tuple
    actions: tuple
    flow: Flow
    frames: Frames
    stop: dict  # what test_stop of the suite uses; a missing key raises

    @classmethod
    def convert(cls, name, value):
        one = {"launch": Launch, "timeouts": Timeouts, "flow": Flow, "frames": Frames}
        many = {"nodes": Node, "topics": Topic, "services": Served, "actions": Served}
        if name in one:
            return one[name].from_dict(value)
        if name in many:
            return tuple(map(many[name].from_dict, value))
        return value

    @classmethod
    def load(cls, folder):
        text = (Path(folder) / "expectations.yaml").read_text(encoding="utf-8")
        return cls.from_dict(yaml.safe_load(text))
