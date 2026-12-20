"""The drive stack's steering solver, with hand checked expectations."""

import math
import random

import pytest
from rover_drive_kinematics.angles.wrap import Angles
from rover_drive_kinematics.forward.body_fit import BodyFit
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_limits import SwerveLimits
from rover_drive_kinematics.swerve.swerve_solver import SwerveSolver
from rover_node_kit.values.ramp import Ramp

pytestmark = pytest.mark.unit

GEO = GeometryLoader.load(GeometryLoader.default_path())
DT = 0.01


def settle(solver, want, seconds=3.0):
    out = None
    for _ in range(int(seconds / DT)):
        out = solver.step(want, DT)
    return out


@pytest.mark.parametrize("speed", [0.5, -0.5])
def test_straight_driving_keeps_the_wheels_straight(speed):
    angles, speeds = settle(SwerveSolver(GEO), (speed, 0.0, 0.0))
    assert angles == pytest.approx([0.0] * 4, abs=1e-6)
    assert speeds == pytest.approx([speed / GEO.wheel_radius] * 4)


@pytest.mark.parametrize("side", [0.5, -0.5])
def test_crab_stays_within_the_steer_limit(side):
    angles, speeds = settle(SwerveSolver(GEO, mode="crab"), (0.0, side, 0.0))
    assert [abs(a) for a in angles] == pytest.approx([math.pi / 2] * 4, abs=1e-3)
    assert all(abs(a) <= SwerveLimits().steer_limit + 1e-9 for a in angles)
    assert all(
        math.copysign(1, v * math.sin(a)) == math.copysign(1, side)
        for a, v in zip(angles, speeds, strict=True)
    )


def crab_then(want, first=(0.0, 0.6, 0.0), seconds=6.0):
    """A solver after a full left crab, then `want` for the seconds: the speed it gives the body."""
    solver = SwerveSolver(GEO, mode="crab")
    settle(solver, first, 6.0)
    forward, side = [], []
    for _ in range(int(seconds / DT)):
        angles, speeds = solver.step(want, DT)
        forward.append(
            sum(v * GEO.wheel_radius * math.cos(a) for a, v in zip(angles, speeds, strict=True)) / 4
        )
        side.append(
            sum(v * GEO.wheel_radius * math.sin(a) for a, v in zip(angles, speeds, strict=True)) / 4
        )
    return angles, forward, side


@pytest.mark.parametrize("forward", [0.0, 0.02, -0.02, 0.04, 0.05, -0.05])
def test_crab_from_full_left_to_full_right_stays_at_the_limit_and_reverses(forward):
    # a stick is never exactly sideways: a little forward must not turn the wheels the long way
    angles, along, side = crab_then((forward, -0.6, 0.0))
    assert max(abs(v) for v in along) < 0.01  # no forward bump on the way
    assert side[-1] == pytest.approx(-0.6, abs=0.01)
    assert all(a == pytest.approx(math.pi / 2, abs=0.01) for a in angles)  # the wheels never left


def test_crab_a_diagonal_is_not_snapped_to_sideways():
    # 60 deg from forward is far from sideways: the wheels turn to it, the rover goes forward too
    want = (0.6 * math.cos(math.radians(-60)), 0.6 * math.sin(math.radians(-60)), 0.0)
    angles, along, side = crab_then(want)
    assert all(a == pytest.approx(math.radians(-60), abs=0.02) for a in angles)
    assert along[-1] > 0.25 and side[-1] < -0.45


def test_crab_just_outside_the_snap_still_follows_the_stick():
    # 0.1 of the sideways speed is the snap; 0.2 is 11 deg off sideways and is followed
    solver = SwerveSolver(GEO, mode="crab")
    out = settle(solver, (0.12, 0.6, 0.0), 6.0)[0]
    assert out == pytest.approx([math.atan2(0.6, 0.12)] * 4, abs=0.02)


@pytest.mark.parametrize("want", [(0.03, 0.0), (-0.02, 0.03), (0.0, -0.04), (0.035, -0.035)])
def test_crab_a_command_below_the_speed_cutoff_moves_nothing(want):
    # a stick resting near centre has no direction worth turning the wheels for
    angles, speeds = settle(SwerveSolver(GEO, mode="crab"), (*want, 0.0), 2.0)
    assert angles == pytest.approx([0.0] * 4, abs=1e-9)
    assert speeds == pytest.approx([0.0] * 4, abs=1e-9)


def test_crab_a_command_just_above_the_speed_cutoff_is_followed():
    angles, speeds = settle(SwerveSolver(GEO, mode="crab"), (0.0, 0.06, 0.0), 3.0)
    assert angles == pytest.approx([math.pi / 2] * 4, abs=1e-3)
    assert all(v > 0.0 for v in speeds)


def test_crab_a_start_from_rest_keeps_the_stick_direction():
    # x and y ramped apart would set off at 45 deg and then bend to the stick's 59 deg
    solver = SwerveSolver(GEO, mode="crab")
    for _ in range(int(2.0 / DT)):
        solver.step((0.3, 0.5, 0.0), DT)
        vx, vy, _ = solver.have
        assert math.atan2(vy, vx) == pytest.approx(math.atan2(0.5, 0.3), abs=1e-9)


def test_crab_letting_go_keeps_the_wheels_on_their_diagonal():
    # x and y ramped apart would reach zero one after the other and swing the wheels sideways
    solver = SwerveSolver(GEO, mode="crab")
    settle(solver, (0.3, 0.5, 0.0), 4.0)
    diagonal = math.atan2(0.5, 0.3)
    for _ in range(int(2.0 / DT)):
        angles, _ = solver.step((0.0, 0.0, 0.0), DT)
        assert angles == pytest.approx([diagonal] * 4, abs=math.radians(1))
    assert solver.have == [0.0, 0.0, 0.0]


def test_a_left_turn_counter_steers_the_rear():
    (fl, fr, bl, br), _ = settle(SwerveSolver(GEO), (0.5, 0.0, 0.5))
    assert fl > 0 and fr > 0 and bl < 0 and br < 0


def test_ackermann_keeps_the_tightest_arc():
    solver = SwerveSolver(GEO, SwerveLimits(min_turn_radius=0.8))
    _, speeds = settle(solver, (0.2, 0.0, 5.0))
    _, _, omega = BodyFit.solve(GEO, solver.wheel_angle, speeds)
    assert abs(omega) <= 0.2 / 0.8 + 1e-3


def test_spot_turns_about_the_centre():
    solver = SwerveSolver(GEO, mode="spot")
    angles, speeds = settle(solver, (0.0, 0.0, 0.5))
    vx, vy, omega = BodyFit.solve(GEO, angles, speeds)
    assert (vx, vy) == pytest.approx((0.0, 0.0), abs=2e-3)
    assert omega == pytest.approx(0.5, abs=2e-3)
    for angle, station in zip(angles, GEO.stations, strict=True):
        # each wheel points along the circle round the centre, forward or reversed
        assert math.cos(angle) * station.x + math.sin(angle) * station.y == pytest.approx(
            0.0, abs=2e-3
        )


def test_spot_ignores_forward_speed_and_clamps_the_rate():
    solver = SwerveSolver(GEO, mode="spot")
    angles, speeds = settle(solver, (1.0, 1.0, 9.0))
    vx, vy, omega = BodyFit.solve(GEO, angles, speeds)
    assert (vx, vy) == pytest.approx((0.0, 0.0), abs=2e-3)
    assert omega == pytest.approx(SwerveLimits().max_spin_rate, abs=2e-3)


@pytest.mark.parametrize("mode", ["crab", "spot"])
def test_a_zero_command_holds_the_wheel_angles(mode):
    solver = SwerveSolver(GEO, mode=mode)
    settle(solver, (0.3, 0.3, 0.5))
    settle(solver, (0.0, 0.0, 0.0))
    held = list(solver.wheel_angle)
    angles, speeds = settle(solver, (0.0, 0.0, 0.0))
    assert angles == pytest.approx(held)
    assert speeds == pytest.approx([0.0] * 4, abs=1e-9)


def test_steering_is_rate_limited():
    solver = SwerveSolver(GEO, SwerveLimits(max_wheel_turn_rate=2.0), mode="crab")
    previous = list(solver.wheel_angle)
    for _ in range(100):
        angles, _ = solver.step((0.0, 0.5, 0.0), DT)
        assert all(abs(a - p) <= 2.0 * DT + 1e-9 for a, p in zip(angles, previous, strict=True))
        previous = angles


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
@pytest.mark.parametrize("axis", [0, 1, 2])
def test_a_command_that_is_not_finite_is_zero(axis, bad):
    want = [0.3, 0.0, 0.0]
    want[axis] = bad
    _, speeds = SwerveSolver(GEO).step(want, DT)
    assert speeds == [0.0] * 4


def test_explicit_mode_integrates_the_aim_and_holds_it():
    solver = SwerveSolver(GEO, mode="explicit")
    settle(solver, (0.0, 0.0, 0.5), 1.0)
    assert solver.aim == pytest.approx(0.5, abs=0.02)
    angles, speeds = settle(solver, (0.4, 0.0, 0.0), 2.0)
    assert angles == pytest.approx([solver.aim] * 4, abs=1e-6)
    assert speeds == pytest.approx([0.4 / GEO.wheel_radius] * 4)


def test_entering_explicit_sweeps_to_straight():
    solver = SwerveSolver(GEO, mode="crab")
    settle(solver, (0.0, 0.5, 0.0), 2.0)
    solver.set_mode("explicit")
    angles, _ = settle(solver, (0.0, 0.0, 0.0), 4.0)
    assert angles == pytest.approx([0.0] * 4, abs=1e-3)


def test_entering_explicit_takes_over_the_angle_and_sweeps_at_the_explicit_rate():
    solver = SwerveSolver(GEO, mode="crab")
    settle(solver, (0.0, 0.5, 0.0), 2.0)
    start = solver.wheel_angle[0]
    solver.set_mode("explicit")
    assert solver.aim == start
    rate = SwerveLimits().explicit_max_steer_rate
    angles, _ = settle(solver, (0.0, 0.0, 0.0), 0.5)
    assert angles == pytest.approx([start - rate * 0.5] * 4, abs=2 * rate * DT)


def test_steering_during_the_entry_sweep_continues_from_where_the_wheels_are():
    solver = SwerveSolver(GEO, mode="crab")
    settle(solver, (0.0, 0.5, 0.0), 2.0)
    solver.set_mode("explicit")
    settle(solver, (0.0, 0.0, 0.0), 0.5)
    taken = solver.aim
    assert taken == pytest.approx(math.pi / 2 - 0.5, abs=0.05)  # still far from straight
    angles, _ = settle(solver, (0.0, 0.0, 0.2), 0.5)
    assert solver.aim == pytest.approx(taken + 0.2 * 0.5, abs=0.01)
    assert angles == pytest.approx([solver.aim] * 4, abs=1e-6)


def test_seeding_clamps_to_the_steer_limit():
    solver = SwerveSolver(GEO)
    solver.seed([3.0, -3.0, 0.2, 0.0])
    assert solver.wheel_angle == pytest.approx([1.5708, -1.5708, 0.2, 0.0])


@pytest.mark.parametrize("name", ["explicit_pid", "fly"])
def test_an_unknown_mode_is_refused(name):
    with pytest.raises(ValueError):
        SwerveSolver(GEO).set_mode(name)


def test_the_wheel_fit_returns_the_commanded_motion():
    solver = SwerveSolver(GEO)
    angles, speeds = settle(solver, (0.6, 0.0, 0.4), 4.0)
    vx, vy, omega = BodyFit.solve(GEO, angles, speeds)
    assert (vx, vy) == pytest.approx((0.6, 0.0), abs=1e-3)
    assert omega == pytest.approx(0.4, abs=1e-2)


def test_a_station_is_a_place_only():
    assert [(s.x, s.y) for s in GEO.stations] == [(s.x, s.y) for s in GEO.stations]
    assert not hasattr(GEO.stations[0], "steer_sign") and not hasattr(
        GEO.stations[0], "drive_joint"
    )


def test_ramp_and_angle_step():
    assert Ramp.toward(0.0, 1.0, 0.25) == 0.25
    assert Ramp.toward(0.0, -1.0, 0.25) == -0.25
    # a steering joint has stops: the way to a target is the plain difference, never round the back
    assert Angles.step(math.radians(-90), math.radians(90), math.radians(1)) == pytest.approx(
        math.radians(-89)
    )
    assert Angles.step(math.radians(90), math.radians(-90), math.radians(1)) == pytest.approx(
        math.radians(89)
    )


def test_explicit_mode_turns_wheels_at_the_stops_back_through_zero():
    # the shared aim at +limit with wheels at -limit: the gap is just above pi, and a wrapped
    # step took it as the way round the back, to -270 deg
    limit = SwerveLimits().steer_limit
    solver = SwerveSolver(GEO, mode="explicit")
    solver.wheel_angle = [limit, -limit, limit, -limit]
    solver.aim, solver.zeroing = limit, False  # the aim is at the left stop
    for _ in range(400):
        angles, _speeds = solver.step((0.0, 0.0, 0.0), DT)
        assert all(abs(a) <= limit + 1e-9 for a in angles)
    assert angles == pytest.approx([limit] * 4)


def test_no_mode_change_or_command_ever_sets_a_wheel_beyond_the_steer_limit_or_turns_it_round():
    limits = SwerveLimits()
    dt = 0.02
    biggest = limits.max_wheel_turn_rate * dt + 1e-9
    rnd = random.Random(7)
    for _ in range(60):
        solver = SwerveSolver(GEO)
        solver.seed([0.0] * 4)
        before = list(solver.wheel_angle)
        for _ in range(40):
            solver.set_mode(rnd.choice(["ackermann", "crab", "spot", "explicit"]))
            want = tuple(rnd.choice(values) for values in ((0, 0.6, -0.6),) * 2 + ((0, 0.8, -0.8),))
            for _ in range(rnd.choice([1, 20, 100, 300])):
                angles, _speeds = solver.step(want, dt)
                assert all(abs(a) <= limits.steer_limit + 1e-9 for a in angles)
                # a turn the long way round shows as a step far beyond the turn rate
                assert all(abs(a - b) <= biggest for a, b in zip(angles, before, strict=True))
                before = list(angles)


@pytest.mark.parametrize("mode", ["crab", "ackermann", "spot", "explicit"])
@pytest.mark.parametrize("want", [(1.0, 1.0, 0.0), (2.5, 2.5, 0.0), (-1.0, 1.0, 0.0)])
def test_no_mode_drives_faster_than_max_speed(mode, want):
    solver = SwerveSolver(GEO, mode=mode)
    angles, speeds = settle(solver, want)
    vx, vy, _ = BodyFit.solve(GEO, angles, speeds)
    assert math.hypot(vx, vy) <= SwerveLimits().max_speed + 1e-3


def test_crab_keeps_the_direction_when_the_speed_is_clamped():
    angles, speeds = settle(SwerveSolver(GEO, mode="crab"), (2.5, 2.5, 0.0))
    vx, vy, _ = BodyFit.solve(GEO, angles, speeds)
    half = 0.6 / math.sqrt(2.0)  # max_speed 0.6 along the diagonal
    assert (vx, vy) == pytest.approx((half, half), abs=2e-3)


def test_a_mode_change_does_not_carry_the_ramp_of_an_ignored_axis():
    solver = SwerveSolver(GEO, mode="spot")
    settle(solver, (1.0, 0.0, 0.0))  # spot ignores vx, but the ramp used to run on
    solver.set_mode("ackermann")
    _, speeds = solver.step((1.0, 0.0, 0.0), DT)
    ramp_step = SwerveLimits().max_speed / SwerveLimits().speed_ramp_time * DT
    assert max(abs(s) for s in speeds) * GEO.wheel_radius <= ramp_step + 1e-9


@pytest.mark.parametrize("dt", [math.nan, math.inf, 0.0, -0.01])
def test_a_bad_dt_makes_no_step(dt):
    solver = SwerveSolver(GEO, mode="crab")
    settle(solver, (0.5, 0.5, 0.0), seconds=0.5)
    have, angles = list(solver.have), list(solver.wheel_angle)
    out = solver.step((0.5, 0.5, 0.0), dt)
    assert solver.have == have and solver.wheel_angle == angles
    assert all(math.isfinite(a) for a in out[0]) and all(math.isfinite(s) for s in out[1])
