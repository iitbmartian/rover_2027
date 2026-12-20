"""A run of the arm joints: unlock, engage, move, settle, and every way it can fail. No ROS."""

import math
from dataclasses import replace

import pytest
from rover_arm_control.motion.joint_view import JointStatus
from rover_arm_control.motion.motion_run import (
    STILL,
    WAKE,
    MotionRun,
    MotionTimes,
    Phase,
    SpeedPath,
)
from rover_arm_kinematics.path.trajectory import PathLimits, Trajectory

pytestmark = pytest.mark.unit

TIMES = MotionTimes(
    unlock=0.1, engage_timeout=2.0, stop=0.5, settle_timeout=1.0, goal_tolerance=0.01
)
STEP = 0.02
LIMITS = PathLimits((0.2, 0.2), (0.4, 0.4))


class Bench:
    """Two joints that do at once what the run tells them."""

    def __init__(self, path=None, joints=("shoulder", "elbow"), hold=0.0):
        path = path or Trajectory.between((0.0, 0.0), (0.2, 0.4), LIMITS)
        self.run = MotionRun(joints, path, TIMES, hold)
        self.states = {j: JointStatus(0.0, 0.0, "rest") for j in joints}
        self.now, self.follow = 50.0, True
        self.sent = []

    def step(self):
        self.now += STEP
        commands = self.run.step(self.states, self.now)
        self.sent.append(commands)
        for joint, command in commands.items():
            velocity, position = command
            if command == STILL or not self.follow:
                continue
            speed = math.isnan(position)
            self.set(joint, mode="velocity" if speed else "position")
            if not speed:
                self.set(joint, angle=position)
        return commands

    def set(self, joint, **changes):
        self.states[joint] = replace(self.states[joint], **changes)

    def until(self, phase, limit=20.0):
        end = self.now + limit
        while self.run.phase is not phase:
            assert self.now < end, f"still {self.run.phase}, {self.run.outcome}"
            self.step()


def is_still(command):
    return command[0] == 0.0 and math.isnan(command[1])


def test_a_run_unlocks_engages_and_arrives():
    bench = Bench()
    bench.until(Phase.ENGAGE)
    assert len(bench.sent) >= 5 and all(is_still(c) for s in bench.sent for c in s.values())
    bench.step()
    bench.until(Phase.DONE)
    assert bench.run.outcome.success
    assert bench.sent[-1] == {"shoulder": (0.0, 0.2), "elbow": (0.0, 0.4)}


def test_the_path_waits_at_its_start_until_every_joint_is_in_closed_loop():
    bench = Bench()
    bench.follow = False
    bench.until(Phase.ENGAGE)
    bench.set("shoulder", mode="position")
    bench.set("elbow", mode="starting")
    for _ in range(50):
        assert bench.step() == {"shoulder": (0.0, 0.0), "elbow": (0.0, 0.0)}
    bench.set("elbow", mode="position")
    bench.step()
    assert bench.run.phase is Phase.MOVE


def test_a_fault_from_before_the_run_is_unlocked_and_one_during_the_start_ends_it():
    bench = Bench()
    bench.set("elbow", mode="fault", reason="old")
    for _ in range(20):
        bench.step()
    assert bench.run.phase is Phase.UNLOCK
    bench.set("elbow", mode="rest", reason="")
    bench.follow = False
    bench.until(Phase.ENGAGE)
    bench.set("elbow", mode="fault", reason="error 0x40")
    assert all(is_still(c) for c in bench.step().values())
    assert bench.run.outcome.message == "the elbow stopped: error 0x40"


def test_joints_that_never_start_end_the_run_with_their_state():
    bench = Bench()
    bench.follow = False
    bench.until(Phase.DONE, limit=3.0)
    assert bench.run.outcome.message.startswith("the joints did not start: shoulder rest")


@pytest.mark.parametrize(
    "joint, changes, why",
    (
        ("shoulder", {"mode": "fault", "reason": "not following"}, "shoulder stopped: not follow"),
        ("elbow", {"mode": "rest"}, "elbow left closed loop"),
        ("elbow", {"mode": ""}, "nothing heard of the elbow"),
        ("shoulder", {"angle": math.nan}, "shoulder has no angle"),
    ),
)
def test_one_joint_that_fails_stops_both(joint, changes, why):
    bench = Bench()
    bench.until(Phase.MOVE)
    for _ in range(20):
        bench.step()
    bench.set(joint, **changes)
    assert all(is_still(c) for c in bench.step().values())
    assert why in bench.run.outcome.message and not bench.run.outcome.success
    assert all(is_still(c) for c in bench.step().values())  # and it stays so


def test_a_cancel_slows_down_on_the_path_and_ends_where_it_comes_to_rest():
    bench = Bench()
    bench.until(Phase.MOVE)
    for _ in range(50):
        bench.step()
    bench.run.stop()
    first = len(bench.sent)
    bench.until(Phase.DONE)
    speeds = [s["elbow"][0] for s in bench.sent[first - 1 :]]
    assert speeds == sorted(speeds, reverse=True) and speeds[-1] == 0.0
    assert 0.4 < (len(bench.sent) - first) * STEP < 0.7
    assert 0.0 < bench.states["elbow"].angle < 0.4
    assert bench.run.outcome.message == "cancelled"


def test_a_cancel_before_the_motion_ends_at_once():
    bench = Bench()
    bench.step()
    bench.run.stop()
    assert bench.run.outcome.message == "cancelled"


def test_a_joint_that_stops_short_is_a_failure_and_a_late_one_is_not():
    for angle, success in ((0.15, False), (0.195, True)):
        bench = Bench()
        bench.until(Phase.MOVE)
        bench.follow = False
        bench.set("shoulder", angle=angle)
        bench.set("elbow", angle=0.4)
        bench.until(Phase.DONE)
        assert bench.run.outcome.success is success
    assert Bench().run.outcome is None


def test_a_hold_keeps_the_end_for_its_time():
    bench = Bench(hold=1.0)
    bench.until(Phase.SETTLE)
    start = bench.now
    bench.until(Phase.DONE)
    assert bench.now - start == pytest.approx(1.0, abs=0.05)
    assert bench.run.remaining <= 0.05


def test_a_speed_run_needs_no_angle_and_wakes_the_axis_without_a_motion():
    bench = Bench(SpeedPath(0.2, 0.4, 2.0), joints=("elbow",))
    bench.set("elbow", angle=math.nan, reason="no zero")
    bench.until(Phase.ENGAGE)
    command = bench.step()["elbow"]
    assert command[0] == WAKE and math.isnan(command[1])
    bench.until(Phase.DONE)
    speeds = [s["elbow"][0] for s in bench.sent]
    assert max(speeds) == pytest.approx(0.2) and speeds[-1] == 0.0
    assert bench.run.outcome.success


def test_a_speed_run_backwards_turns_backwards():
    path = SpeedPath(-0.2, 0.4, 2.0)
    assert path.sample(1.0)[1] == [-0.2] and path.sample(0.1)[1] == [pytest.approx(-0.04)]
    assert path.sample(2.5)[1][0] == 0.0
