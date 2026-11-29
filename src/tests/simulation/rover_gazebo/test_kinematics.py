"""Four-wheel-steer kinematics: body command in, steering angles and wheel speeds out.

Geometry is written out here, from the CAD numbers, so the tests do not depend on any file.
Steady-state values were worked out from v_wheel = v_body + omega x r: for each wheel station
(x, y) the ground velocity is (vx - w*y, vy + w*x), the wheel points along it, folded to the
nearer of itself and its reverse, and rolls at the speed along that direction.
Joint order is front-left, front-right, back-left, back-right.
"""

import math

import pytest
from rover_gazebo.kinematics import DriveLimits, FourWheelSteer, Station

pytestmark = pytest.mark.unit

RADIUS = 0.14985
STATIONS = [
    Station(x=0.372365, y=0.218, steer_sign=-1.0, drive_sign=1.0),  # FL
    Station(x=0.372365, y=-0.218, steer_sign=-1.0, drive_sign=1.0),  # FR
    Station(x=-0.372365, y=0.218, steer_sign=-1.0, drive_sign=1.0),  # BL
    Station(x=-0.371204, y=-0.218, steer_sign=-1.0, drive_sign=-1.0),  # BR, mounted mirrored
]
DT = 0.01


def make(mode="ackermann"):
    return FourWheelSteer(STATIONS, RADIUS, DriveLimits(), DT, mode=mode)


def settle(sim, want, steps=300):
    cmd = None
    for _ in range(steps):
        cmd = sim.step(want)
    return cmd


def test_ackermann_forward_and_left_counter_steers_front_and_back():
    cmd = settle(make(), (0.5, 0.0, 0.3))
    assert cmd.steer == pytest.approx([-0.251593, -0.195064, 0.251593, 0.194471], abs=1e-5)
    assert cmd.wheel == pytest.approx([2.99451, 3.846045, 2.99451, -3.845596], abs=1e-4)


def test_ackermann_reverse_and_left():
    cmd = settle(make(), (-0.5, 0.0, 0.3))
    assert cmd.steer == pytest.approx([0.195064, 0.251593, -0.195064, -0.250841], abs=1e-5)
    assert cmd.wheel == pytest.approx([-3.846045, -2.99451, -3.846045, 2.993932], abs=1e-4)


def test_ackermann_straight_has_all_wheels_straight_at_equal_speed():
    cmd = settle(make(), (0.5, 0.0, 0.0))
    assert cmd.steer == pytest.approx([0.0] * 4, abs=1e-9)
    assert cmd.wheel == pytest.approx([0.5 / RADIUS] * 3 + [-0.5 / RADIUS], abs=1e-6)


def test_ackermann_yaw_rate_is_capped_by_the_tightest_turn_radius():
    # at 0.2 m/s and a 0.8 m minimum radius the yaw rate is capped at 0.25 rad/s, whatever is asked
    capped = settle(make(), (0.2, 0.0, 1.0))
    assert capped.steer == pytest.approx([-0.569173, -0.350664, 0.569173, 0.349658], abs=1e-5)


def test_commanded_speed_above_the_limit_is_clamped():
    sim = make()
    settle(sim, (3.0, 0.0, 0.0))
    assert sim.have[0] == pytest.approx(1.0)


def test_crab_diagonal_points_all_wheels_the_same_way():
    cmd = settle(make("crab"), (0.3, 0.3, 0.0))
    assert cmd.steer == pytest.approx([-math.pi / 4] * 4, abs=1e-6)
    assert cmd.wheel == pytest.approx([2.831258] * 3 + [-2.831258], abs=1e-5)


def test_spot_turn_counter_clockwise_points_wheels_across_the_chassis():
    cmd = settle(make("spot"), (0.0, 0.0, 0.5))
    assert cmd.steer == pytest.approx([1.041146, -1.041146, -1.041146, 1.039784], abs=1e-5)
    assert cmd.wheel == pytest.approx([-1.439725, 1.439725, -1.439725, -1.436383], abs=1e-5)


def test_spot_turn_clockwise_reverses_wheel_speeds_only():
    ccw = settle(make("spot"), (0.0, 0.0, 0.5))
    cw = settle(make("spot"), (0.0, 0.0, -0.5))
    assert cw.steer == pytest.approx(ccw.steer, abs=1e-9)
    assert cw.wheel == pytest.approx([-v for v in ccw.wheel], abs=1e-9)


def test_speed_ramps_up_at_max_speed_over_ramp_time():
    sim = make()
    for _ in range(10):
        sim.step((0.5, 0.0, 0.0))
    assert sim.have[0] == pytest.approx(10 * (1.0 / 1.2) * 0.01)


def test_speed_ramps_down_at_the_same_rate_after_the_command_stops():
    sim = make()
    for _ in range(100):
        sim.step((0.5, 0.0, 0.0))
    before = sim.have[0]
    for _ in range(10):
        sim.step((0.0, 0.0, 0.0))
    assert sim.have[0] == pytest.approx(before - 10 * (1.0 / 1.2) * 0.01)


def test_changing_mode_moves_the_wheels_gradually():
    sim = make()
    for _ in range(100):
        before = sim.step((0.5, 0.0, 0.3)).steer
    sim.set_mode("spot")
    after = sim.step((0.5, 0.0, 0.3)).steer
    assert (
        max(abs(a - b) for a, b in zip(after, before, strict=False)) <= 2.0 * DT + 1e-9
    )  # max_wheel_turn_rate


# -- explicit mode
def test_explicit_sweeps_the_shared_aim_at_the_commanded_rate_and_holds_it():
    sim = make("explicit")
    for _ in range(100):
        cmd = sim.step((0.5, 0.0, 0.2618))
    assert sim.steer_aim == pytest.approx(0.2618)
    assert cmd.steer == pytest.approx([-0.2618] * 4)
    for _ in range(200):
        cmd = sim.step((0.5, 0.0, 0.0))
    assert sim.steer_aim == pytest.approx(0.2618)
    assert cmd.wheel == pytest.approx([3.33667] * 3 + [-3.33667], abs=1e-4)


def test_explicit_sweep_rate_is_capped_at_the_ceiling_then_the_aim_at_its_limit():
    sim = make("explicit")
    for _ in range(100):
        sim.step((0.0, 0.0, 5.0))
    assert sim.steer_aim == pytest.approx(1.0)  # 1.0 rad/s ceiling for 1 s
    for _ in range(200):
        sim.step((0.0, 0.0, 5.0))
    assert sim.steer_aim == pytest.approx(1.5708)  # explicit_max_steer_angle


def test_entering_explicit_sweeps_turned_wheels_back_to_straight():
    sim = make()
    sim.wheel_angle = [0.6] * 4
    sim.last_fl_angle = 0.6
    sim.set_mode("explicit")
    for _ in range(50):
        sim.step((0.0, 0.0, 0.0))
    assert sim.steer_aim == pytest.approx(0.6 - 0.01 * 50)  # 1 rad/s sweep, 0.01 per step
    for _ in range(60):
        sim.step((0.0, 0.0, 0.0))
    assert sim.steer_aim == 0.0


def test_explicit_pid_mode_returns_targets_not_commands():
    sim = make("explicit_pid")
    cmd = settle(sim, (0.4, 0.0, 0.0), steps=10)
    assert cmd.kind == "pid_target"
    assert make("explicit").step((0.4, 0.0, 0.0)).kind == "ideal"


# -- bad input, wanted behavior (see the fault report)
@pytest.mark.parametrize(
    "want",
    [
        (float("nan"), 0.0, 0.0),
        (0.0, float("nan"), 0.0),
        (0.0, 0.0, float("nan")),
        (float("inf"), 0.0, 0.0),
        (0.5, 0.0, float("-inf")),
    ],
)
@pytest.mark.parametrize("mode", ["ackermann", "crab", "spot", "explicit"])
def test_non_finite_command_is_treated_as_stop(mode, want):
    sim = make(mode)
    cmd = settle(sim, want, steps=300)
    assert all(abs(v) < 1e-9 for v in cmd.wheel)
    assert all(abs(a) < 1e-9 for a in cmd.steer)
