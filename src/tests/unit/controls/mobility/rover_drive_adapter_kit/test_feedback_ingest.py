"""JointIngest against a stand-in node."""

from types import SimpleNamespace

import pytest
from rover_drive_adapter_kit.simulator.joint_ingest import JointIngest
from rover_drive_adapter_kit.simulator.joint_map import JointMap

pytestmark = pytest.mark.unit


class Stamp:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    def to_msg(self):
        return f"t{self.nanoseconds}"


class FakeNode:
    """The attributes and calls the feedback classes read from a node."""

    def __init__(self, params=None, now=5):
        self._params = params or {}
        self._now = now
        self.warnings = []
        self.maps = {}
        self.pos, self.vel, self.drive_pos, self.src_time = {}, {}, {}, {}
        self.var, self.applied = {}, {}
        self.new_joints, self.marked = set(), []
        self.max_angle, self.max_speed = 3.0, 10.0
        self.mod_seq = {"fl": 7}
        self.health = None

    def get_parameters_by_prefix(self, prefix):
        start = prefix + "."
        return {
            k[len(start) :]: SimpleNamespace(value=v)
            for k, v in self._params.items()
            if k.startswith(start)
        }

    def module_extra(self, wheel):
        return 0, {}

    def get_clock(self):
        return SimpleNamespace(now=lambda: Stamp(self._now))

    def get_logger(self):
        return SimpleNamespace(warn=lambda text, **_: self.warnings.append(text))

    def mark_new(self, joints):
        self.marked.extend(joints)

    def module_health(self, wheel):
        return self.health


def test_ingest_stores_mapped_joints_and_drops_implausible_values():
    node = FakeNode()
    node.maps = {
        "fl_steer": JointMap("fl_steer", "FLE", "joint_states"),
        "fl_drive": JointMap("fl_drive", "FLW", "joint_states"),
    }
    msg = SimpleNamespace(name=["FLE", "FLW"], position=[0.5, 2.0], velocity=[0.1, 99.0])
    JointIngest(node).take("joint_states", msg)
    assert node.pos == {"fl_steer": 0.5} and node.vel == {"fl_steer": 0.1}
    assert node.marked == ["fl_steer"]
    assert node.warnings and "fl_drive" in node.warnings[0]


def test_ingest_ignores_another_topic():
    node = FakeNode()
    node.maps = {"fl_steer": JointMap("fl_steer", "FLE", "joint_states")}
    JointIngest(node).take("other", SimpleNamespace(name=["FLE"], position=[0.5], velocity=[]))
    assert node.pos == {}


def test_a_joint_whose_main_value_is_not_finite_stores_nothing():
    node = FakeNode()
    node.maps = {"fl_steer": JointMap("fl_steer", "FLE", "joint_states")}
    msg = SimpleNamespace(name=["FLE"], position=[float("nan")], velocity=[0.1])
    JointIngest(node).take("joint_states", msg)
    assert node.pos == {} and node.vel == {} and node.marked == []
