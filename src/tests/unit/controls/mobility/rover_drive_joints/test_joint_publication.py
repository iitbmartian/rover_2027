"""mobility/joint_states goes out only when all four steering joints are usable."""

import pytest
from rover_drive_joints.health.joint_publication import JointPublication
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS

pytestmark = pytest.mark.unit


def test_all_steering_and_all_drive_joints_go_out_in_the_joint_order():
    verdict = JointPublication.decide(list(reversed(JOINTS)))
    assert verdict.published and verdict.names == JOINTS and verdict.held_back == ()


def test_a_missing_drive_joint_is_left_out_and_holds_nothing_back():
    usable = [j for j in JOINTS if j != "fl_drive"]
    verdict = JointPublication.decide(usable)
    assert verdict.published
    assert "fl_drive" not in verdict.names and set(STEER_JOINTS) <= set(verdict.names)


def test_no_drive_joint_at_all_still_publishes_the_steering():
    verdict = JointPublication.decide(list(STEER_JOINTS))
    assert verdict.names == STEER_JOINTS


def test_one_steering_joint_missing_publishes_nothing_and_names_it():
    usable = [j for j in JOINTS if j != "br_steer"]
    verdict = JointPublication.decide(usable)
    assert not verdict.published and verdict.names == ()
    assert verdict.held_back == ("br_steer",)


def test_the_joint_comes_back_at_once_when_the_steering_recovers():
    assert not JointPublication.decide(list(DRIVE_JOINTS)).published
    assert JointPublication.decide(list(JOINTS)).published


def test_the_top_row_says_which_steering_joint_held_it_back_and_why():
    verdict = JointPublication.decide([j for j in JOINTS if j != "fl_steer"])
    reasons = {"fl_steer": "magnet_missing"}
    assert (
        JointPublication.top_row_text(verdict, reasons) == "not published: fl_steer magnet_missing"
    )
    assert JointPublication.top_row_text(JointPublication.decide(JOINTS), {}) == "published"
