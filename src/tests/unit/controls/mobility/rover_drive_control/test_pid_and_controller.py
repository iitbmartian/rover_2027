"""PID, the eight loops, and a closed loop with the solver and the motor model."""

import math

import pytest
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.pid.pid import Pid
from rover_drive_control.pid.pid_gains import PidGains
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_solver import SwerveSolver
from rover_motor_model.joint_plant import JointPlant
from rover_motor_model.motor_settings import MotorParams, PlantParams
from rover_node_kit.values.wheels import WHEELS

pytestmark = pytest.mark.unit

DT = 0.01
STEER = PidGains(kp=3.0, ki=1.0, kd=0.1, i_limit=0.3, d_filter_tau=0.01, deadzone=0.002)
DRIVE = PidGains(kp=0.3, ki=1.0, kv=1 / 16.0, ks=0.03, i_limit=0.5, hold_i_limit=0.3)


def test_the_integrator_does_not_run_away_when_saturated():
    pid = Pid(PidGains(kp=1.0, ki=10.0, i_limit=5.0))
    for _ in range(500):
        pid.update(100.0, 0.0, DT)
    assert pid.integral < 1.0
    assert pid.output == pytest.approx(1.0)


def test_feedforward_alone():
    pid = Pid(PidGains(kv=0.1, ks=0.05))
    assert pid.update(5.0, 5.0, DT) == pytest.approx(0.55)
    assert pid.update(0.0, 0.0, DT) == pytest.approx(0.0)


def test_an_angular_error_takes_the_short_way():
    pid = Pid(PidGains(kp=1.0, angular=True))
    pid.update(math.pi - 0.1, -math.pi + 0.1, DT)
    assert pid.error == pytest.approx(-0.2)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("which", ["setpoint", "measurement"])
def test_an_input_that_is_not_finite_drops_the_effort(which, bad):
    pid = Pid(PidGains(kp=1.0, ki=1.0))
    assert pid.update(1.0, 0.0, DT) > 0.9
    values = {"setpoint": 1.0, "measurement": 0.0, which: bad}
    assert pid.update(values["setpoint"], values["measurement"], DT) == 0.0
    assert pid.integral == 0.0


def test_rates_that_are_not_finite_are_ignored():
    pid = Pid(PidGains(kp=0.5, kd=0.1, kr=0.1))
    u = pid.update(1.0, 0.0, DT, measured_rate=math.nan, setpoint_rate=math.nan)
    assert u == pytest.approx(0.5)


@pytest.mark.parametrize(
    "gains",
    [PidGains(kp=math.nan), PidGains(ki=-1.0), PidGains(out_limit=2.0), PidGains(kv=math.inf)],
)
def test_bad_gains_are_refused_by_name(gains):
    with pytest.raises(ValueError, match="parameter steer\\."):
        gains.check("steer")


def test_wheel_without_feedback_gets_no_effort():
    ctl = WheelController(WHEELS, STEER, DRIVE)
    u = ctl.update({"fl_steer": 0.1, "fl_drive": 2.0}, {}, {}, DT)
    assert set(u.values()) == {0.0}


def test_a_parked_wheel_rolls_free_while_it_steers():
    ctl = WheelController(["fl"], STEER, DRIVE, steer_release=0.1)
    u = ctl.update({"fl_steer": 1.0, "fl_drive": 0.0}, {"fl_steer": 0.0}, {"fl_drive": 3.0}, DT)
    assert u["fl_drive"] == 0.0 and u["fl_steer"] != 0.0


def test_the_closed_loop_reaches_a_crab_command():
    geometry = GeometryLoader.load(GeometryLoader.default_path())
    drive_motor, steer_motor = MotorParams(gear_ratio=50), MotorParams(gear_ratio=100)
    solver = SwerveSolver(geometry, mode="crab")
    ctl = WheelController(WHEELS, STEER, DRIVE)
    plants = {}
    for w in WHEELS:
        plants[f"{w}_steer"] = JointPlant(steer_motor, PlantParams(0.05, 2.0, 3.0, -1.75, 1.75))
        plants[f"{w}_drive"] = JointPlant(drive_motor, PlantParams(0.3, 0.5, 2.0))
    for _ in range(int(4.0 / DT)):
        angles, speeds = solver.step((0.4, 0.4, 0.0), DT)
        setpoints = {}
        for i, w in enumerate(WHEELS):
            setpoints[f"{w}_steer"], setpoints[f"{w}_drive"] = angles[i], speeds[i]
        u = ctl.update(
            setpoints,
            {j: p.pos for j, p in plants.items()},
            {j: p.vel for j, p in plants.items()},
            DT,
        )
        for joint, plant in plants.items():
            for _ in range(10):
                plant.step(u[joint], DT / 10)
    want = 0.4 * math.sqrt(2) / geometry.wheel_radius
    for w in WHEELS:
        assert abs(plants[f"{w}_steer"].pos - math.pi / 4) < math.radians(2)
        assert abs(plants[f"{w}_drive"].vel - want) < 0.05 * want


@pytest.mark.parametrize("gap", ["no_position", "no_velocity", "nan_position", "nan_velocity"])
def test_a_missing_measurement_resets_the_loop_state(gap):
    ctl = WheelController(["fl"], STEER, DRIVE)
    pos, vel = {"fl_steer": 0.0}, {"fl_drive": 0.0}
    for _ in range(50):
        ctl.update({"fl_steer": 0.1, "fl_drive": 1.0}, pos, vel, DT)
    assert ctl.pids["fl_steer"].integral != 0.0 and ctl.pids["fl_drive"].integral != 0.0
    if gap == "no_position":
        pos = {}
    elif gap == "no_velocity":
        vel = {}
    elif gap == "nan_position":
        pos = {"fl_steer": math.nan}
    else:
        vel = {"fl_drive": math.nan}
    ctl.update({"fl_steer": 0.1, "fl_drive": 1.0}, pos, vel, DT)
    lost_drive = gap in ("no_velocity", "nan_velocity")
    assert ctl.pids["fl_drive"].integral == 0.0
    assert (ctl.pids["fl_steer"].integral == 0.0) == (not lost_drive)


def state(pid):
    values = (pid.integral, pid.d_state, pid.output, pid.error, pid.prev_meas)
    return [v for v in values if v is not None]


@pytest.mark.parametrize("gains", [DRIVE, STEER, PidGains(kp=1.0, ki=1.0, angular=True, kd=0.1)])
@pytest.mark.parametrize(
    "setpoint, measurement, dt",
    [
        (1e308, -1e308, DT),
        (-1e308, 1e308, DT),
        (1.0, 1e308, DT),
        (1e308, 0.0, DT),
        (1.0, 0.0, math.inf),
        (1.0, 0.0, 1e308),
    ],
)
def test_absurd_finite_input_never_leaves_a_state_that_is_not_finite(
    gains, setpoint, measurement, dt
):
    pid = Pid(gains)
    pid.update(1.0, 0.0, DT)
    for args in ((setpoint, measurement, dt), (1.0, 0.0, DT), (setpoint, measurement, dt)):
        assert math.isfinite(pid.update(*args))
        assert all(math.isfinite(v) for v in state(pid))
    for _ in range(3):
        assert math.isfinite(pid.update(1.0, 0.0, DT))
        assert all(math.isfinite(v) for v in state(pid))


def test_steering_past_a_stop_turns_back_through_its_range():
    """The short way from 170 to -170 deg is through the back, where the steering stop is. New
    gains while the loops run must not bring the wrapping back."""
    loops = WheelController(("fl",), PidGains(kp=1.0), PidGains(kp=0.3))
    target, angle = {"fl_steer": math.radians(-170)}, {"fl_steer": math.radians(170)}
    assert loops.update(target, angle, {}, 0.01)["fl_steer"] < 0
    loops.set_gains(PidGains(kp=2.0), PidGains(kp=0.3))
    assert loops.update(target, angle, {}, 0.01)["fl_steer"] < 0
