"""The parameters of arm_ik: what is live, what is refused, and the rules they make."""

import math

import pytest
import yaml
from rover_arm_control.ik.ik_parameters import IkParameterTable
from rover_arm_control.motion.motion_parameters import MotionParameters
from rover_configs import ConfigFiles
from rover_node_kit.node.live_changes import LIVE
from rover_test_utils.params import flatten

pytestmark = pytest.mark.unit

TABLE = IkParameterTable.build()
TEXT = ConfigFiles().path("arm/nodes/ik.yaml").read_text(encoding="utf-8")
CURRENT = flatten(yaml.safe_load(TEXT)["arm_ik"]["ros__parameters"])


def test_the_file_has_exactly_the_parameters_of_the_table():
    assert set(CURRENT) == set(TABLE.rows)


def test_every_value_but_the_rate_is_live():
    assert {n for n, row in TABLE.rows.items() if row[0] != LIVE} == {"update_rate"}
    assert "start" in TABLE.refusal({"update_rate": 20.0}, CURRENT)


@pytest.mark.parametrize(
    "changed",
    (
        {"tool.speed": 0.0},
        {"tool.speed": 0.5},  # above tool.top_speed
        {"joint_speeds.elbow": -0.1},
        {"joint_accelerations.shoulder": math.nan},
        {"wrist_pitch": 1.7},
        {"solver.iterations": 0},
        {"solver.tolerance": 0.0},
        {"start_margin": 0.5},
        {"motion.engage_timeout": 0.0},
        {"update_rate": 20.0},
        {"unknown": 1.0},
    ),
)
def test_a_bad_value_is_refused(changed):
    assert TABLE.refusal(changed, CURRENT)


def test_the_values_reach_the_rules_by_their_joints():
    rules = IkParameterTable.plan_rules(CURRENT.__getitem__)
    assert rules.joint_speeds == (0.262, 0.524) and rules.tool_acceleration == 0.2
    times = MotionParameters.times(CURRENT.__getitem__)
    assert (times.unlock, times.engage_timeout, times.goal_tolerance) == (0.1, 5.0, 0.01)
