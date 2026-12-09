"""MotorParameters, JointIngest and ModuleState against a stand-in node."""

import math
from types import SimpleNamespace

import pytest
from rover_drive_adapter.feedback.joint_ingest import JointIngest
from rover_drive_adapter.feedback.joint_map import JointMap
from rover_drive_adapter.feedback.module_state import ModuleState
from rover_drive_adapter.motor.motor_parameters import MotorParameters
from rover_drive_adapter.motor.motor_settings import DRIVE_MOTOR, PlantParams
from rover_msgs.msg import WheelModuleState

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
        self.new_data, self.new_joints, self.marked = False, set(), []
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


def test_motor_parameters_override_the_defaults_and_ignore_other_keys():
    node = FakeNode({"drive_motor.gear_ratio": 50, "drive_motor.colour": "red"})
    motor = MotorParameters.motor(node, "drive_motor", DRIVE_MOTOR)
    assert motor.gear_ratio == 50.0 and motor.kt == DRIVE_MOTOR.kt


@pytest.mark.parametrize(
    "key, value", [("kt", -1.0), ("kt", math.nan), ("resistance", 0.0), ("gear_ratio", 0.0)]
)
def test_motor_parameters_refuse_values_out_of_range(key, value):
    with pytest.raises(ValueError, match=key):
        MotorParameters.motor(FakeNode({f"m.{key}": value}), "m", DRIVE_MOTOR)


def test_plant_parameters_keep_the_end_stops_and_refuse_zero_inertia():
    defaults = PlantParams(0.05, 2.0, 3.0, -1.75, 1.75)
    node = FakeNode({"p.viscous": 1.0, "p.pos_min": -9.0})
    plant = MotorParameters.plant(node, "p", defaults)
    assert plant.viscous == 1.0 and plant.pos_min == defaults.pos_min
    with pytest.raises(ValueError, match="inertia"):
        MotorParameters.plant(FakeNode({"p.inertia": 0.0}), "p", defaults)


def test_ingest_stores_mapped_joints_and_drops_implausible_values():
    node = FakeNode()
    node.maps = {
        "fl_steer": JointMap("fl_steer", "FLE", "joint_states"),
        "fl_drive": JointMap("fl_drive", "FLW", "joint_states"),
    }
    msg = SimpleNamespace(name=["FLE", "FLW"], position=[0.5, 2.0], velocity=[0.1, 99.0])
    JointIngest(node).take("joint_states", msg)
    assert node.pos == {"fl_steer": 0.5} and node.vel == {"fl_steer": 0.1}
    assert node.marked == ["fl_steer"] and node.new_data
    assert node.warnings and "fl_drive" in node.warnings[0]


def test_ingest_ignores_another_topic():
    node = FakeNode()
    node.maps = {"fl_steer": JointMap("fl_steer", "FLE", "joint_states")}
    JointIngest(node).take("other", SimpleNamespace(name=["FLE"], position=[0.5], velocity=[]))
    assert node.pos == {} and not node.new_data


def test_module_state_flags_present_joints_and_health():
    node = FakeNode()
    node.pos, node.vel = {"fl_steer": 0.2}, {"fl_steer": 0.0, "fl_drive": 1.5}
    node.src_time = {"fl_steer": Stamp(3), "fl_drive": Stamp(4)}
    node.new_joints = {"fl_steer"}
    node.health = (True, False, True)
    state = ModuleState(node).of("fl", {"fl_steer"}, "now")
    flag = WheelModuleState
    assert state["flags"] == (
        flag.STEER_VALID | flag.STEER_NEW | flag.HEALTH_REPORTED | flag.MAG_OK | flag.LIMIT_SWITCH
    )
    assert state["sample_time"] == "t3" and state["seq"] == 7
    assert state["steer_position"] == 0.2 and math.isnan(state["drive_velocity"])


def test_module_state_without_joints_uses_the_given_stamp():
    state = ModuleState(FakeNode()).of("fl", set(), "now")
    assert state["flags"] == 0 and state["sample_time"] == "now"
