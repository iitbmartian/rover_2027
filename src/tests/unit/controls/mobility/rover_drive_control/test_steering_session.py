"""The command streams, the wait after an e-stop and the steering rate of explicit mode."""

import pytest
from rclpy.time import Time
from rover_drive_control.steering.steering_session import SessionSettings, SteeringSession
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_solver import SwerveSolver

pytestmark = pytest.mark.unit


def at(seconds):
    return Time(nanoseconds=int((100.0 + seconds) * 1e9))


def session(mode="ackermann", timeout=0.5):
    geometry = GeometryLoader.load(GeometryLoader.default_path())
    settings = SessionSettings(timeout, release_settle=0.2, zero=0.001, dt=0.01)
    return SteeringSession(SwerveSolver(geometry, mode=mode), settings)


def explicit_session():
    s = session("explicit")
    s.solver.zeroing = False  # past the sweep to straight on entry
    return s


def run(s, steps=50, body=(0.0, 0.0, 0.0), rate=None, start=0.0):
    for i in range(steps):
        now = at(start + i * 0.01)
        s.take_velocity(body, now)
        if rate is not None:
            s.take_steer_rate(rate, now)
        out = s.step(now)
    return out


def test_in_explicit_mode_the_steering_rate_moves_the_shared_angle():
    s = explicit_session()
    run(s, rate=0.2)
    assert s.solver.aim == pytest.approx(0.1)  # 0.2 rad/s for 0.5 s


def test_in_explicit_mode_the_yaw_rate_of_the_velocity_command_does_not_steer():
    s = explicit_session()
    run(s, body=(0.0, 0.0, 0.5))
    assert s.solver.aim == 0.0


def test_the_steering_rate_works_without_a_velocity_command():
    s = explicit_session()
    s.take_steer_rate(0.2, at(0.0))
    s.step(at(0.0))
    assert s.solver.aim == pytest.approx(0.002)


def test_a_silent_steering_rate_stops_the_sweep():
    s = explicit_session()
    s.take_steer_rate(0.2, at(0.0))
    s.step(at(1.0))
    assert s.solver.aim == 0.0


def test_other_modes_ignore_the_steering_rate():
    s = session()
    angles, _, speeds = run(s, rate=0.5)
    assert angles == [0.0] * 4 and speeds == [0.0] * 4


@pytest.mark.parametrize("body,rate", [((0.5, 0.0, 0.0), 0.0), ((0.0, 0.0, 0.0), 0.2)])
def test_a_release_in_explicit_mode_waits_for_both_commands_to_be_let_go(body, rate):
    s = explicit_session()
    run(s, body=body, rate=rate)
    s.set_estop(True, at(0.5))
    assert s.set_estop(False, at(0.5))
    run(s, body=body, rate=rate, start=0.5)
    assert not s.gate.open
    run(s, steps=1, rate=0.0, start=1.0)
    assert s.gate.open


def test_a_zero_within_the_settle_time_does_not_end_the_wait():
    s = session()
    run(s, body=(0.5, 0.0, 0.0))
    s.set_estop(True, at(0.5))
    s.set_estop(False, at(0.5))
    s.take_velocity((0.0, 0.0, 0.0), at(0.6))
    assert not s.gate.open
    s.take_velocity((0.0, 0.0, 0.0), at(0.8))
    assert s.gate.open


def released(mode="ackermann"):
    """A session whose sender was held back by the mux during a stop, released at 2.0 s."""
    s = explicit_session() if mode == "explicit" else session()
    run(s, body=(0.5, 0.0, 0.0))
    s.set_estop(True, at(0.5))
    s.set_estop(False, at(2.0))
    return s


def test_a_held_command_after_a_silent_stop_waits_for_a_zero():
    s = released()
    run(s, steps=300, body=(0.5, 0.0, 0.0), start=2.0)
    assert not s.gate.open
    run(s, body=(0.5, 0.0, 0.0), start=8.0)  # a pause of a sender already heard does not count
    assert not s.gate.open


def test_a_zero_steering_rate_does_not_let_go_of_a_held_velocity():
    s = released("explicit")
    s.take_steer_rate(0.0, at(2.5))
    assert not s.gate.open


def test_a_zero_after_a_silent_stop_ends_the_wait():
    s = released()
    s.take_velocity((0.0, 0.0, 0.0), at(2.5))
    assert s.gate.open


def stopped_and_released(mode="ackermann"):
    """An e-stop with no sender running, released at 1.0 s."""
    s = explicit_session() if mode == "explicit" else session()
    s.set_estop(True, at(0.0))
    s.set_estop(False, at(1.0))
    return s


@pytest.mark.parametrize("first", [1.5, 4.0, 3600.0])
def test_a_sender_first_heard_after_the_release_gets_no_motion_before_its_zero(first):
    s = stopped_and_released()
    _, _, speeds = run(s, body=(0.5, 0.0, 0.0), start=first)
    assert speeds == [0.0] * 4
    run(s, steps=1, start=first + 1.0)
    _, _, speeds = run(s, body=(0.5, 0.0, 0.0), start=first + 1.1)
    assert min(speeds) > 0.0


def test_a_steering_rate_first_heard_long_after_the_release_waits_for_a_zero():
    s = stopped_and_released("explicit")
    s.take_steer_rate(0.2, at(60.0))
    s.step(at(60.0))
    assert s.solver.aim == 0.0
    s.take_steer_rate(0.0, at(61.0))
    s.take_steer_rate(0.2, at(61.1))
    s.step(at(61.1))
    assert s.solver.aim == pytest.approx(0.002)


def test_a_sender_that_stops_before_going_quiet_is_not_lost():
    s = session()
    run(s, body=(0.5, 0.0, 0.0))
    s.take_velocity((0.0, 0.0, 0.0), at(0.5))
    assert not s.sender_lost(at(2.0))


def test_a_sender_that_goes_quiet_while_moving_is_lost_and_the_rover_stops():
    s = session()
    run(s, body=(0.5, 0.0, 0.0))
    assert not s.sender_lost(at(0.6))
    assert s.sender_lost(at(2.0))
    for _ in range(300):
        _, _, speeds = s.step(at(2.0))
    assert speeds == [0.0] * 4


@pytest.mark.parametrize("last_rate,lost", [(0.2, True), (0.0, False)])
def test_in_explicit_mode_a_sender_lost_while_steering_counts(last_rate, lost):
    s = explicit_session()
    s.take_steer_rate(last_rate, at(0.0))
    s.take_velocity((0.0, 0.0, 0.0), at(0.0))
    assert s.sender_lost(at(1.0)) is lost
