"""Steering stays within the shared range, and a wheel past a limit comes back from that limit."""

import math

import pytest
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.pid.pid_gains import PidGains
from rover_node_kit.values.rover_values import RoverValues

pytestmark = pytest.mark.unit

DT = 0.01
LIMIT = math.radians(110)
STEER = PidGains(kp=3.0, out_limit=1.0)
DRIVE = PidGains(kp=0.3)


def loops(limit=LIMIT):
    return WheelController(("fl",), STEER, DRIVE, cos_scaling=False, steer_limit=limit)


def effort(ctl, setpoint, position):
    out = ctl.update({"fl_steer": setpoint, "fl_drive": 0.0}, {"fl_steer": position}, {}, DT)
    return out["fl_steer"]


def path(start, setpoint, steps=2000):
    """Positions of a steering joint whose rate is its effort, from start towards setpoint."""
    ctl, pos, seen = loops(), start, [start]
    for _ in range(steps):
        pos += effort(ctl, setpoint, pos) * DT
        seen.append(pos)
    return seen


def test_the_shared_range_is_110_degrees():
    assert RoverValues.limits()["steer_limit"] == pytest.approx(LIMIT, abs=1e-4)


@pytest.mark.parametrize("setpoint", [math.radians(150), math.radians(-150), 10.0, -10.0])
def test_a_setpoint_past_the_limit_is_held_at_the_limit(setpoint):
    edge = math.copysign(LIMIT, setpoint)
    assert effort(loops(), setpoint, edge) == pytest.approx(0.0)


@pytest.mark.parametrize("start, setpoint", [(120, -100), (-120, 100), (179, -179), (-179, 179)])
def test_a_wheel_past_a_limit_comes_back_through_zero(start, setpoint):
    seen = path(math.radians(start), math.radians(setpoint))
    steps = [b - a for a, b in zip(seen, seen[1:], strict=False)]
    toward = math.copysign(1.0, setpoint - start)
    assert all(s * toward >= 0.0 for s in steps)  # never the other way round
    aim = max(-LIMIT, min(LIMIT, math.radians(setpoint)))
    assert seen[-1] == pytest.approx(aim, abs=1e-3)


@pytest.mark.parametrize("start, setpoint", [(120, 110), (-120, -110), (120, 150), (-120, -150)])
def test_a_wheel_past_a_limit_turns_back_to_the_nearest_limit(start, setpoint):
    command = effort(loops(), math.radians(setpoint), math.radians(start))
    assert command * start < 0.0  # 120 turns down, -120 turns up
    end = path(math.radians(start), math.radians(setpoint))[-1]
    assert end == pytest.approx(math.copysign(LIMIT, start), abs=1e-3)


def test_a_setpoint_that_is_not_finite_still_gives_no_effort():
    assert effort(loops(), math.nan, 0.5) == 0.0


def test_the_remote_config_carries_the_limit():
    assert loops().config()["steer_limit"] == pytest.approx(LIMIT)


def test_without_a_limit_any_setpoint_is_followed():
    assert effort(loops(math.inf), 3.0, 2.9) > 0.0


OVERRUN = math.radians(10)


def guarded():
    return WheelController(
        ("fl",), STEER, DRIVE, cos_scaling=False, steer_limit=LIMIT, steer_overrun=OVERRUN
    )


def reversed_path(ctl, start, setpoint, steps=3000):
    """A wheel whose motor turns the wrong way: the loop pushes it further from the setpoint."""
    pos, seen = start, [start]
    for _ in range(steps):
        pos -= effort(ctl, setpoint, pos) * DT
        seen.append(pos)
    return seen


@pytest.mark.parametrize("setpoint", [0.3, -0.3])
def test_a_reversed_wheel_is_cut_just_past_the_margin(setpoint):
    ctl = guarded()
    seen = reversed_path(ctl, 0.0, setpoint)
    assert max(abs(p) for p in seen) < LIMIT + OVERRUN + math.radians(2) + 0.02
    assert ctl.overrun.cut == {"fl_steer"}
    assert effort(ctl, setpoint, seen[-1]) == 0.0


def test_a_cut_wheel_stays_cut_through_a_loop_reset():
    ctl = guarded()
    reversed_path(ctl, 0.0, 0.3)
    ctl.reset()  # a short loss of feedback restarts the loops
    assert effort(ctl, 0.0, 0.0) == 0.0
    ctl.clear_cut()  # the brake
    assert effort(ctl, 0.3, 0.0) > 0.0


@pytest.mark.parametrize("start", [130, -130])
def test_a_wheel_past_the_margin_that_comes_back_is_not_cut(start):
    ctl = guarded()
    pos = math.radians(start)
    for _ in range(2000):
        pos += effort(ctl, 0.0, pos) * DT
    assert ctl.overrun.cut == set()
    assert pos == pytest.approx(0.0, abs=math.radians(1))


def test_a_wheel_resting_past_the_margin_with_a_jittery_angle_is_not_cut():
    ctl = guarded()
    for k in range(500):  # 142 deg, the reading jittering by 0.4 deg, a noisy measured rate
        jitter = math.radians(0.4) * (1 if k % 3 else -1)
        ctl.update(
            {"fl_steer": 0.0}, {"fl_steer": math.radians(142) + jitter}, {"fl_steer": 0.3}, DT
        )
    assert ctl.overrun.cut == set()


def test_a_wheel_two_degrees_further_out_than_its_innermost_angle_is_cut():
    ctl = guarded()
    for deg in (130, 128, 129, 130.5):
        ctl.update({"fl_steer": 0.0}, {"fl_steer": math.radians(deg)}, {}, DT)
    assert ctl.overrun.cut == {"fl_steer"}


def test_the_remote_config_carries_the_margin():
    assert guarded().config()["steer_overrun"] == pytest.approx(OVERRUN)
