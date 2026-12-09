"""Feedback judged per wheel: which wheels are stale, and what their loops do alone."""

import math

import pytest
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_control.loops.loop_inputs import InputLimits, LoopInputs
from rover_drive_control.loops.stale_feedback import StaleFeedback
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.pid.pid_gains import PidGains
from rover_node_kit.values.wheels import WHEELS

pytestmark = pytest.mark.unit

DT = 0.01
STEER = PidGains(kp=3.0, ki=1.0, i_limit=0.3)
DRIVE = PidGains(kp=0.3, ki=1.0, kv=1 / 16.0, i_limit=0.5)
SETPOINTS = {**dict.fromkeys(STEER_JOINTS, 0.0), **dict.fromkeys(DRIVE_JOINTS, 1.5)}
POSITIONS = dict.fromkeys(STEER_JOINTS, 0.0)
VELOCITIES = dict.fromkeys(DRIVE_JOINTS, 1.0)


class Seconds:
    """A time with the two things Freshness reads."""

    def __init__(self, seconds):
        self.nanoseconds = round(seconds * 1e9)

    def __sub__(self, other):
        return Seconds((self.nanoseconds - other.nanoseconds) * 1e-9)


def loops():
    return WheelController(WHEELS, STEER, DRIVE, cos_scaling=False)


def run(ctl, stale=(), steps=1):
    for _ in range(steps):
        out = ctl.update(SETPOINTS, POSITIONS, VELOCITIES, DT, stale=stale)
    return out


def test_a_stale_drive_joint_stops_only_its_own_loop():
    ctl = loops()
    out = run(ctl, stale={"fl_drive"})
    assert out["fl_drive"] == 0.0
    assert out["fl_steer"] == 0.0  # its steering has no error to correct
    assert all(out[j] > 0.0 for j in DRIVE_JOINTS if j != "fl_drive")


def test_a_stale_steering_joint_stops_both_loops_of_its_wheel():
    out = run(loops(), stale={"br_steer"})
    assert out["br_steer"] == 0.0 and out["br_drive"] == 0.0
    assert all(out[f"{w}_drive"] > 0.0 for w in ("fl", "fr", "bl"))


def test_a_stale_wheel_resets_its_integrator_and_the_others_keep_theirs():
    ctl = loops()
    run(ctl, steps=30)
    kept = ctl.pids["fr_drive"].integral
    assert ctl.pids["fl_drive"].integral > 0.0
    run(ctl, stale={"fl_drive"})
    assert ctl.pids["fl_drive"].integral == 0.0
    assert ctl.pids["fr_drive"].integral >= kept


def test_a_stale_wheel_resumes_alone_from_a_fresh_integrator():
    ctl = loops()
    before = run(ctl, steps=30)["fl_drive"]
    wound_up = ctl.pids["fl_drive"].integral
    run(ctl, stale={"fl_drive"}, steps=5)
    back = run(ctl)["fl_drive"]
    assert 0.0 < back < before
    assert ctl.pids["fl_drive"].integral < wound_up


def test_every_wheel_stale_gives_zero_effort_everywhere():
    out = run(loops(), stale=set(JOINTS))
    assert out == dict.fromkeys(JOINTS, 0.0)


def test_nothing_stale_changes_nothing():
    assert run(loops(), stale=()) == run(loops())


def test_inputs_name_the_joints_with_old_feedback():
    inputs = LoopInputs(InputLimits(0.2, 0.3, DT, 0.25))
    for joint in JOINTS:
        inputs.feedback_time[joint] = Seconds(10.0)
    inputs.feedback_time["fl_drive"] = Seconds(9.6)
    del inputs.feedback_time["br_steer"]
    stale = inputs.stale(Seconds(10.1))
    assert stale.joints == {"fl_drive", "br_steer"}
    assert stale.ages["fl_drive"] == pytest.approx(0.5)
    assert math.isinf(stale.ages["br_steer"])
    assert not inputs.stale(Seconds(10.1)).everything


def test_feedback_from_the_future_counts_as_stale():
    inputs = LoopInputs(InputLimits(0.2, 0.3, DT, 0.25))
    inputs.feedback_time = dict.fromkeys(JOINTS, Seconds(20.0))
    assert inputs.stale(Seconds(10.0)).everything


def test_the_text_names_each_stale_wheel_once_with_its_oldest_age():
    stale = StaleFeedback({"fl_steer": 0.3, "fl_drive": 0.42, "br_drive": float("inf")})
    assert stale.wheels() == {"fl": 0.42, "br": float("inf")}
    assert stale.text() == "fl: no feedback for 0.4 s, br: no feedback yet"


def test_no_stale_joint_is_falsy_with_an_empty_text():
    assert not StaleFeedback() and StaleFeedback().text() == ""
    assert StaleFeedback(dict.fromkeys(JOINTS, 1.0)).everything


def test_the_other_loops_give_the_same_effort_as_without_a_stale_wheel():
    healthy = run(loops(), steps=10)
    one_lost = run(loops(), stale={"bl_drive"}, steps=10)
    assert one_lost["bl_drive"] == 0.0
    assert {j: u for j, u in one_lost.items() if j != "bl_drive"} == {
        j: u for j, u in healthy.items() if j != "bl_drive"
    }
