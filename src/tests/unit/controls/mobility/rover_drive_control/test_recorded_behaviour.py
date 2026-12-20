"""What the drive nodes do with scripted joint states today, pinned before PR 4 changes them.

Each test feeds the pure classes behind a node the way the node does, so a later change of the
nodes shows here first. Tests of what PR 4 removes name the removed thing.
"""

import math

import pytest
from rover_drive_control.loops.drive_state import DriveStateMachine, StateInputs
from rover_drive_control.loops.loop_inputs import InputLimits, LoopInputs
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.odometry.pose_integrator import PoseIntegrator
from rover_drive_control.pid.pid_gains import PidGains
from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.forward.body_fit import BodyFit
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.unit

DT = 0.01
STEER = PidGains(kp=3.0, ki=1.0, i_limit=0.3)
DRIVE = PidGains(kp=0.3, ki=1.0, kv=0.2, i_limit=0.5)
GEOMETRY = GeometryLoader.load(GeometryLoader.default_path())


class Clock:
    """A time with the two things Freshness reads."""

    def __init__(self, seconds):
        self.nanoseconds = round(seconds * 1e9)

    def __sub__(self, other):
        return Clock((self.nanoseconds - other.nanoseconds) * 1e-9)


class Stamp:
    sec = 0
    nanosec = 0


def joint_states(angle=0.0, speed=1.0, drop=()):
    """The dicts a joint_states message gives: steering angles and drive speeds."""
    pos = {j: angle for j in STEER_JOINTS if j not in drop}
    vel = {j: speed for j in DRIVE_JOINTS if j not in drop}
    return pos, vel


def setpoints(angle=0.0, speed=2.0):
    return {**dict.fromkeys(STEER_JOINTS, angle), **dict.fromkeys(DRIVE_JOINTS, speed)}


# -- odometry ----------------------------------------------------------------
def test_odometry_follows_scripted_joint_states_straight_ahead():
    pose = PoseIntegrator(max_gap=0.5)
    pos, vel = joint_states(0.0, 2.0)  # rad/s
    for step in range(101):
        motion = BodyFit.solve(
            GEOMETRY, [pos[j] for j in STEER_JOINTS], [vel[j] for j in DRIVE_JOINTS]
        )
        out = pose.advance(*motion, step * 0.02)
    assert out.x == pytest.approx(2.0 * GEOMETRY.wheel_radius * 2.0, rel=1e-6)
    assert out.y == pytest.approx(0.0, abs=1e-9) and out.yaw == pytest.approx(0.0, abs=1e-9)


def test_odometry_with_all_wheels_at_a_right_angle_drives_sideways():
    pos, vel = joint_states(math.pi / 2, 1.0)
    vx, vy, wz = BodyFit.solve(
        GEOMETRY, [pos[j] for j in STEER_JOINTS], [vel[j] for j in DRIVE_JOINTS]
    )
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy == pytest.approx(GEOMETRY.wheel_radius)
    assert wz == pytest.approx(0.0, abs=1e-9)


# -- joint_states reader -----------------------------------------------------
def test_a_message_gives_its_values_by_name_and_leaves_out_what_is_not_finite():
    msg = JointStateMsg.make(
        JointState().header.stamp,
        ["fl_steer", "fl_drive"],
        position=[0.3, math.nan],
        velocity=[0.0, 1.5],
    )
    pos, vel, _ = JointStateMsg.to_dicts(msg)
    assert pos == {"fl_steer": 0.3} and vel == {"fl_steer": 0.0, "fl_drive": 1.5}
    assert JointStateMsg.usable(pos, vel, msg.name) == ["fl_steer", "fl_drive"]


def test_a_drive_joint_without_a_speed_is_not_usable():
    msg = JointStateMsg.make(
        JointState().header.stamp, ["fl_drive"], position=[5.0], velocity=[math.nan]
    )
    pos, vel, _ = JointStateMsg.to_dicts(msg)
    assert JointStateMsg.usable(pos, vel, msg.name) == []


# -- the loops on joint states -------------------------------------------------
def loops():
    return WheelController(WHEELS, STEER, DRIVE, cos_scaling=True)


def test_a_wheel_with_feedback_of_both_joints_runs_its_feed_forward_and_correction():
    ctl = loops()
    pos, vel = joint_states(0.0, 1.0)
    out = ctl.update(setpoints(0.0, 2.0), pos, vel, DT)
    # kv * 2.0 plus kp * (2.0 - 1.0) plus nothing yet from the integrator
    assert out["fl_drive"] == pytest.approx(0.2 * 2.0 + 0.3 * 1.0 + 1.0 * 1.0 * DT)
    assert out["fl_steer"] == 0.0


def test_the_drive_target_shrinks_with_the_cosine_of_the_steering_error():
    ctl = loops()
    pos, vel = joint_states(0.0, 0.0)
    ctl.update(setpoints(math.pi / 3, 2.0), pos, vel, DT)
    assert ctl.drive_target["fl_drive"] == pytest.approx(1.0)
    ctl.update(setpoints(math.pi / 2 + 0.1, 2.0), pos, vel, DT)
    assert ctl.drive_target["fl_drive"] == 0.0


def test_a_drive_joint_without_a_speed_gets_zero_effort_today():
    # PR 4 changes this: the wheel then runs on its feed forward alone
    out = loops().update(setpoints(), *joint_states(0.0, 1.0, drop=("fl_drive",)), DT)
    assert out["fl_drive"] == 0.0
    assert out["fr_drive"] > 0.0


def test_the_static_friction_term_adds_to_a_moving_setpoint_today():
    # PR 4 removes ks from the drive loop
    with_ks = WheelController(["fl"], STEER, PidGains(kv=0.2, ks=0.05))
    without = WheelController(["fl"], STEER, PidGains(kv=0.2))
    state = ({"fl_steer": 0.0}, {"fl_drive": 2.0}, DT)
    sp = {"fl_steer": 0.0, "fl_drive": 2.0}
    assert with_ks.update(sp, *state)["fl_drive"] - without.update(sp, *state)["fl_drive"] == (
        pytest.approx(0.05)
    )


# -- the state of the drive ----------------------------------------------------
def judge(machine, **given):
    base = {"brake": False, "any_fresh": True, "fresh": True, "had_setpoints": True}
    return machine.judge(StateInputs(**{**base, **given}))


def test_the_drive_state_follows_a_scripted_run():
    machine = DriveStateMachine(brake_hold=True, stale_brake=True, remote=False)
    assert judge(machine, had_setpoints=False, fresh=False) == "setpoints_stale"
    assert judge(machine) == "running"
    assert judge(machine, fresh=False) == "braking_stale"
    assert judge(machine, brake=True) == "braking"
    assert judge(machine, brake=True, any_fresh=False) == "brake_cut"
    assert judge(machine, any_fresh=False) == "feedback_stale"


def test_old_feedback_is_judged_joint_by_joint_today():
    # PR 4 replaces this by one rule: no joint_states at all stops the rover
    limits = InputLimits(0.2, 0.3, DT, 0.25)
    inputs = LoopInputs(limits)
    pos, vel = joint_states(0.0, 1.0, drop=("br_drive",))
    inputs.take_feedback(pos, vel, JointStateMsg.usable(pos, vel, [*pos, *vel]), Stamp, Clock(10.0))
    stale = inputs.stale(Clock(10.1))
    assert stale.joints == {"br_drive"}
    assert inputs.stale(Clock(10.5)).everything
