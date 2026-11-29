"""Hand checked cases of the drive solver and its ramps."""

import math
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_kinematics.drive import DriveSolver, Limits
from rover_kinematics.geometry import load_geometry
from rover_kinematics.ramps import angle_ramp, ramp

pytestmark = pytest.mark.unit

GEOMETRY = load_geometry(
    Path(get_package_share_directory("rover_description")) / "config" / "rover_kinematics.yaml"
)
DT = 0.01


def settle(mode, want, steps=600):
    solver = DriveSolver(GEOMETRY, mode)
    for _ in range(steps):
        angles, speeds = solver.step(want, Limits(), DT)
    return solver, angles, speeds


def signed(speeds):
    return [v * s.drive_sign for v, s in zip(speeds, GEOMETRY.stations, strict=True)]


def test_each_station_names_its_two_joints():
    joints = [(s.steer_joint, s.drive_joint) for s in GEOMETRY.stations]
    assert joints == [(f"{w}E_joint", f"{w}D_joint") for w in ("FL", "FR", "BL", "BR")]


def test_ramp_and_angle_ramp():
    assert ramp(0.0, 1.0, 0.25) == 0.25
    assert ramp(0.0, -1.0, 0.25) == -0.25
    assert angle_ramp(math.radians(179), math.radians(-179), math.radians(1)) == pytest.approx(
        -math.pi
    )


def test_straight_ahead_all_wheels_roll_at_the_ground_speed():
    _, angles, speeds = settle("ackermann", (0.5, 0.0, 0.0))
    assert angles == pytest.approx([0.0] * 4)
    assert signed(speeds) == pytest.approx([0.5 / GEOMETRY.wheel_radius] * 4)


def test_ackermann_steers_front_and_rear_opposite_ways():
    _, angles, _ = settle("ackermann", (0.5, 0.0, 0.3))
    aimed = [a * s.steer_sign for a, s in zip(angles, GEOMETRY.stations, strict=True)]
    assert aimed[0] > 0 and aimed[1] > 0 and aimed[2] < 0 and aimed[3] < 0


def test_crab_keeps_all_wheels_parallel():
    solver, _, _ = settle("crab", (0.3, 0.3, 0.0))
    assert solver.wheel_angle == pytest.approx([math.pi / 4] * 4)


def test_spot_points_each_wheel_across_its_radius():
    solver, _, speeds = settle("spot", (0.0, 0.0, 0.5))
    for station, angle in zip(GEOMETRY.stations, solver.wheel_angle, strict=True):
        # pointing along the circle: perpendicular to the radius to that station
        dot = math.cos(angle) * station.x + math.sin(angle) * station.y
        assert dot == pytest.approx(0.0, abs=1e-6)
    radius = math.hypot(GEOMETRY.stations[0].x, GEOMETRY.stations[0].y)
    assert abs(speeds[0]) == pytest.approx(0.5 * radius / GEOMETRY.wheel_radius)


def test_explicit_integrates_the_rate_and_holds_the_aim():
    solver = DriveSolver(GEOMETRY, "explicit")
    for _ in range(100):  # 1 s at 0.25 rad/s
        solver.step((0.0, 0.0, 0.25), Limits(), DT)
    assert solver.steer_aim == pytest.approx(0.25)
    for _ in range(100):
        solver.step((0.0, 0.0, 0.0), Limits(), DT)
    assert solver.steer_aim == pytest.approx(0.25)


def test_entering_explicit_sweeps_from_the_front_left_wheel_to_straight():
    solver, _, _ = settle("ackermann", (0.5, 0.0, 0.5))
    start = solver.last_fl_angle
    assert start > 0
    solver.set_mode("explicit")
    assert solver.steer_aim == start
    for _ in range(200):
        solver.step((0.0, 0.0, 0.0), Limits(), DT)
    assert solver.steer_aim == 0.0


def test_an_unknown_mode_starts_as_ackermann():
    assert DriveSolver(GEOMETRY, "fly").mode == "ackermann"
