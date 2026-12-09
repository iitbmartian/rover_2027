"""ArmMixer: what a stick or key deflection becomes on each arm command topic."""

import math

import pytest
from rover_teleop.arm.arm_mixer import ArmJoint, ArmMixer

pytestmark = pytest.mark.unit

JOINTS = (
    ArmJoint("shoulder", "joint_topic", "vel1"),
    ArmJoint("elbow", "joint_topic", "vel2"),
    ArmJoint("gripper", "gripper_topic", "motor"),
    ArmJoint("gripper_servo", "gripper_topic", "servo", position=True),
)
TOPS = {"shoulder": 0.5, "elbow": 0.25, "gripper": 1.0, "gripper_servo": 0.5}


def mixer(ramp=0.0, stop_ramp=0.0):
    return ArmMixer(JOINTS, ramp, stop_ramp)


def test_the_fields_of_each_topic_follow_the_order_of_the_table():
    assert mixer().fields() == {
        "joint_topic": ("vel1", "vel2"),
        "gripper_topic": ("motor", "servo"),
    }


def test_full_deflection_gives_the_top_value_and_an_untouched_joint_gives_zero():
    values = mixer().step({"shoulder": 1.0, "elbow": -1.0}, TOPS, 0.02)
    assert values == {"joint_topic": (0.5, -0.25), "gripper_topic": (0.0, 0.0)}


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_a_deflection_that_is_not_finite_gives_zero(bad):
    assert mixer().step({"shoulder": bad}, TOPS, 0.02)["joint_topic"] == (0.0, 0.0)


def test_a_deflection_beyond_one_counts_as_one():
    assert mixer().step({"shoulder": 7.0}, TOPS, 0.02)["joint_topic"][0] == 0.5


def test_the_ramp_limits_how_fast_a_joint_reaches_full_deflection():
    ramped = mixer(ramp=2.0)  # full deflection in 0.5 s
    first = ramped.step({"shoulder": 1.0}, TOPS, 0.1)["joint_topic"][0]
    second = ramped.step({"shoulder": 1.0}, TOPS, 0.1)["joint_topic"][0]
    assert (first, second) == pytest.approx((0.1, 0.2))


def test_braking_uses_the_stop_ramp_instead_of_the_ramp():
    ramped = mixer(ramp=1.0, stop_ramp=4.0)
    for _ in range(20):
        ramped.step({"shoulder": 1.0}, TOPS, 0.1)  # up to full deflection
    eased = mixer(ramp=1.0, stop_ramp=4.0)
    for _ in range(20):
        eased.step({"shoulder": 1.0}, TOPS, 0.1)
    braked = ramped.step({}, TOPS, 0.1, braking=True)["joint_topic"][0]
    released = eased.step({}, TOPS, 0.1)["joint_topic"][0]
    assert braked == pytest.approx(0.5 * (1.0 - 0.4))
    assert released == pytest.approx(0.5 * (1.0 - 0.1))


def test_a_position_joint_moves_while_deflected_and_stays_where_it_is_after():
    servo = mixer()
    for _ in range(10):
        values = servo.step({"gripper_servo": 1.0}, TOPS, 0.1)
    assert values["gripper_topic"][1] == pytest.approx(0.5)
    assert servo.step({}, TOPS, 0.1)["gripper_topic"][1] == pytest.approx(0.5)
    assert servo.step({"gripper_servo": -1.0}, TOPS, 0.1)["gripper_topic"][1] == pytest.approx(0.45)


def test_a_position_joint_stops_at_the_end_of_its_range():
    servo = mixer()
    for _ in range(100):
        values = servo.step({"gripper_servo": 1.0}, TOPS, 0.1)
    assert values["gripper_topic"][1] == 1.0


def test_reset_stops_the_ramps_and_keeps_the_position():
    moving = mixer(ramp=1.0)
    for _ in range(30):
        moving.step({"shoulder": 1.0, "gripper_servo": 1.0}, TOPS, 0.1)
    moving.reset()
    values = moving.step({}, TOPS, 0.1)
    assert values["joint_topic"][0] == 0.0
    assert values["gripper_topic"][1] > 0.0


def test_moving_is_true_for_a_velocity_and_false_for_zeros_and_for_a_held_position():
    arm = mixer()
    assert arm.moving(arm.step({"shoulder": 1.0}, TOPS, 0.1))
    assert not arm.moving(arm.step({}, TOPS, 0.1))
    arm.step({"gripper_servo": 1.0}, TOPS, 0.1)  # the servo now sits above zero
    assert not arm.moving(arm.step({}, TOPS, 0.1))
