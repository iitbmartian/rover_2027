"""The duty of the eight joints split into one message per wheel board, all eight checked first."""

import math

import pytest
from rover_actuators.stm32_blackpill.wheel_duties import WheelDuties
from rover_drive_joints.joint_names import JOINTS

pytestmark = pytest.mark.unit


def test_each_wheel_has_its_topic_from_the_template():
    topics = WheelDuties("hw/drive/{w}/duty").topics
    assert topics == {w: f"hw/drive/{w}/duty" for w in ("fl", "fr", "bl", "br")}


def test_a_template_without_the_wheel_is_refused_by_name():
    with pytest.raises(ValueError, match="duty_topic"):
        WheelDuties("hw/drive/duty")


def test_each_wheel_gets_its_drive_and_steering_joint():
    duty = {j: i / 10 for i, j in enumerate(JOINTS)}
    split = WheelDuties.split(duty)
    assert split["fr"] == (["fr_drive", "fr_steer"], [duty["fr_drive"], duty["fr_steer"]])
    assert sorted(split) == ["bl", "br", "fl", "fr"]


@pytest.mark.parametrize("bad", [math.nan, math.inf, 1.01, -1.5, None])
def test_one_bad_joint_of_eight_is_a_problem(bad):
    duty = dict.fromkeys(JOINTS, 0.5)
    duty["bl_steer"] = bad
    assert "bl_steer" in WheelDuties.problem(duty)


def test_a_missing_joint_is_a_problem_and_eight_good_ones_are_none():
    duty = dict.fromkeys(JOINTS, -1.0)
    assert WheelDuties.problem(duty) == ""
    del duty["fr_drive"]
    assert WheelDuties.problem(duty) == "no duty for fr_drive"
