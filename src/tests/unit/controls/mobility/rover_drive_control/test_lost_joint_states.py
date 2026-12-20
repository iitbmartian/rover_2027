"""What the drive does when joint_states stop, or come without a drive joint, and how it resumes."""

import pytest
from rover_drive_control.loops.drive_state import DriveStateMachine, StateInputs
from rover_drive_control.loops.loop_inputs import InputLimits, LoopInputs
from rover_drive_control.loops.rest_rule import RestRule
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.pid.pid_gains import PidGains
from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_node_kit.values.wheels import WHEELS

pytestmark = pytest.mark.unit

DT = 0.01
TIMEOUT = 0.2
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


class Stamp:
    sec = 0
    nanosec = 0


def loops():
    return WheelController(WHEELS, STEER, DRIVE, cos_scaling=False)


def run(ctl, velocities=VELOCITIES, steps=1):
    for _ in range(steps):
        out = ctl.update(SETPOINTS, POSITIONS, velocities, DT)
    return out


# -- a drive joint missing from a message that came --------------------------------------
def test_a_missing_drive_joint_runs_on_the_feed_forward_of_its_setpoint():
    speeds = {j: v for j, v in VELOCITIES.items() if j != "fl_drive"}
    out = run(loops(), speeds)
    assert out["fl_drive"] == pytest.approx(DRIVE.kv * 1.5)
    assert out["fr_drive"] > out["fl_drive"]  # a wheel with a speed adds its correction
    assert out["fl_steer"] == 0.0  # the steering loop of the wheel goes on


def test_a_missing_drive_joint_keeps_no_integrator_and_the_others_keep_theirs():
    ctl = loops()
    run(ctl, steps=30)
    kept = ctl.pids["fr_drive"].integral
    assert ctl.pids["fl_drive"].integral > 0.0
    run(ctl, {j: v for j, v in VELOCITIES.items() if j != "fl_drive"})
    assert ctl.pids["fl_drive"].integral == 0.0
    assert ctl.pids["fr_drive"].integral >= kept


def test_a_drive_joint_that_returns_starts_from_a_fresh_integrator():
    ctl = loops()
    before = run(ctl, steps=30)["fl_drive"]
    run(ctl, {j: v for j, v in VELOCITIES.items() if j != "fl_drive"}, steps=5)
    back = run(ctl)["fl_drive"]
    assert 0.0 < back < before


def test_the_feed_forward_alone_is_zero_for_a_setpoint_that_is_not_a_number():
    ctl = loops()
    sp = {**SETPOINTS, "fl_drive": float("nan")}
    speeds = {j: v for j, v in VELOCITIES.items() if j != "fl_drive"}
    assert ctl.update(sp, POSITIONS, speeds, DT)["fl_drive"] == 0.0


def test_the_other_loops_give_the_same_effort_as_without_a_missing_joint():
    healthy = run(loops(), steps=10)
    one_lost = run(loops(), {j: v for j, v in VELOCITIES.items() if j != "bl_drive"}, steps=10)
    assert {j: u for j, u in one_lost.items() if j != "bl_drive"} == {
        j: u for j, u in healthy.items() if j != "bl_drive"
    }


def test_inputs_name_the_drive_joints_without_a_speed_in_joint_order():
    inputs = LoopInputs(InputLimits(TIMEOUT, 0.3, DT, 0.25))
    inputs.take_feedback(POSITIONS, {"fr_drive": 1.0, "bl_drive": 1.0}, Stamp, Seconds(1.0))
    assert inputs.missing_speeds() == ("fl_drive", "br_drive")


# -- no joint_states at all ---------------------------------------------------------------
def test_joint_states_are_fresh_for_the_feedback_timeout_only():
    inputs = LoopInputs(InputLimits(TIMEOUT, 0.3, DT, 0.25))
    assert not inputs.feedback_fresh(Seconds(1.0))  # none came yet
    inputs.take_feedback(POSITIONS, VELOCITIES, Stamp, Seconds(10.0))
    assert inputs.feedback_fresh(Seconds(10.2))
    assert not inputs.feedback_fresh(Seconds(10.21))


def test_joint_states_from_the_future_are_not_fresh():
    inputs = LoopInputs(InputLimits(TIMEOUT, 0.3, DT, 0.25))
    inputs.take_feedback(POSITIONS, VELOCITIES, Stamp, Seconds(20.0))
    assert not inputs.feedback_fresh(Seconds(10.0))


def test_the_newest_message_replaces_the_last_one():
    inputs = LoopInputs(InputLimits(TIMEOUT, 0.3, DT, 0.25))
    inputs.take_feedback(POSITIONS, VELOCITIES, Stamp, Seconds(1.0))
    inputs.take_feedback(POSITIONS, {"fl_drive": 2.0}, Stamp, Seconds(1.1))
    assert inputs.velocity == {"fl_drive": 2.0}


def test_the_setpoints_are_at_rest_when_no_drive_setpoint_is_above_the_rest_speed():
    inputs = LoopInputs(InputLimits(TIMEOUT, 0.3, DT, 0.25))
    assert inputs.at_rest(0.01)  # none came
    steering = dict.fromkeys(STEER_JOINTS, 0.5)
    inputs.take_setpoints(steering, {}, Seconds(1.0))  # steering only
    assert inputs.at_rest(0.01)
    inputs.take_setpoints(steering, dict.fromkeys(DRIVE_JOINTS, 1.5), Seconds(1.0))
    assert not inputs.at_rest(0.01)
    inputs.take_setpoints(steering, dict.fromkeys(DRIVE_JOINTS, 0.005), Seconds(1.0))
    assert inputs.at_rest(0.01)


# -- stopping and resuming --------------------------------------------------------------
def test_nothing_waits_before_the_first_joint_states():
    rule = RestRule()
    assert not rule.follow(feedback=False, at_rest=False)


def test_a_loss_waits_until_the_command_has_been_at_rest_once():
    rule = RestRule()
    assert not rule.follow(feedback=True, at_rest=False)
    assert rule.follow(feedback=False, at_rest=False)
    assert rule.follow(feedback=True, at_rest=False)  # back, still asked to move
    assert not rule.follow(feedback=True, at_rest=True)  # rested once
    assert not rule.follow(feedback=True, at_rest=False)  # moving again is allowed


def test_a_command_at_rest_during_the_loss_does_not_end_the_wait():
    rule = RestRule()
    rule.follow(feedback=True, at_rest=True)
    rule.follow(feedback=False, at_rest=True)
    assert rule.follow(feedback=False, at_rest=True)
    assert not rule.follow(feedback=True, at_rest=True)


def step(machine, rule, feedback, at_rest, brake=False):
    """One judgement as the node makes it."""
    waiting = rule.follow(feedback, at_rest)
    machine.waiting = waiting and feedback
    return machine.judge(
        StateInputs(brake=brake, feedback=feedback, waiting=waiting, fresh=True, had_setpoints=True)
    )


def test_a_scripted_loss_stops_the_drive_with_the_reason_and_resumes_after_a_rest():
    machine = DriveStateMachine(brake_hold=True, stale_brake=True, remote=False)
    rule = RestRule()
    assert step(machine, rule, True, False) == "running"
    assert step(machine, rule, False, False) == "feedback_stale"
    machine.enter("feedback_stale")
    assert machine.reason == "no_joint_states"
    assert step(machine, rule, True, False) == "feedback_stale"  # back, still moving
    machine.enter("feedback_stale")
    assert "waiting for the command to be at rest" in machine.reason
    assert step(machine, rule, True, True) == "running"


def test_a_brake_is_judged_before_the_wait():
    machine = DriveStateMachine(brake_hold=True, stale_brake=True, remote=False)
    rule = RestRule()
    step(machine, rule, True, False)
    step(machine, rule, False, False)
    assert step(machine, rule, True, False, brake=True) == "braking"
    assert step(machine, rule, False, False, brake=True) == "brake_cut"


def test_every_joint_gets_zero_effort_when_the_state_is_not_active():
    # the node sends zeros for a state outside ACTIVE_STATES, as feedback_stale is
    from rover_drive_control.loops.drive_state import ACTIVE_STATES

    assert "feedback_stale" not in ACTIVE_STATES
