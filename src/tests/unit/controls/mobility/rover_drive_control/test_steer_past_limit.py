"""A steering joint has hard stops: past one, the loop turns it back through its range."""

import math

import pytest
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.pid.pid import Pid
from rover_drive_control.pid.pid_gains import PidGains
from rover_drive_kinematics.angles.wrap import Angles
from rover_motor_model.joint_plant import JointPlant
from rover_motor_model.motor_settings import MotorParams, PlantParams
from rover_node_kit.values.rover_values import RoverValues

pytestmark = pytest.mark.unit

DT = 0.01
LIMIT = RoverValues.limits()["steer_limit"]
STEER = PidGains(kp=3.0, ki=1.0, kd=0.1, i_limit=0.3, d_filter_tau=0.01, deadzone=0.002)
DRIVE = PidGains(kp=0.3, ki=1.0, kv=1 / 16.0, ks=0.03, i_limit=0.5, hold_i_limit=0.3)


def effort(position, setpoint):
    """The steering effort of one wheel loop at a position, for a setpoint."""
    loops = WheelController(("fl",), STEER, DRIVE)
    return loops.update({"fl_steer": setpoint}, {"fl_steer": position}, {}, DT)["fl_steer"]


@pytest.mark.parametrize(
    "position, setpoint", [(2.1, -1.5), (-2.1, 1.5), (1.75, -1.5), (-1.75, 1.2)]
)
def test_a_wheel_past_a_stop_is_pushed_back_through_its_range(position, setpoint):
    assert effort(position, setpoint) * position < 0.0


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_a_wheel_at_one_stop_is_not_pushed_into_it_by_a_setpoint_at_the_other(sign):
    assert effort(sign * LIMIT, -sign * LIMIT) * sign < 0.0


@pytest.mark.parametrize("start, goal", [(1.75, -1.5), (-1.75, 1.5), (2.1, -1.0)])
def test_a_wheel_pressed_on_a_stop_comes_back_to_a_setpoint_across_its_range(start, goal):
    loops = WheelController(("fl",), STEER, DRIVE)
    plant = JointPlant(MotorParams(gear_ratio=100), PlantParams(0.05, 2.0, 3.0, -2.5, 2.5))
    plant.pos = start
    for _ in range(int(4.0 / DT)):
        u = loops.update({"fl_steer": goal}, {"fl_steer": plant.pos}, {"fl_steer": plant.vel}, DT)
        for _ in range(10):
            plant.step(u["fl_steer"], DT / 10)
    assert abs(plant.pos - goal) < math.radians(3)


def test_inside_its_range_the_loop_gives_the_same_error_as_before():
    grid = [i * LIMIT / 10 for i in range(-10, 11)]
    for position in grid:
        for setpoint in grid:
            if abs(setpoint - position) > math.pi:
                continue  # the one sliver the wrap got wrong
            loops = WheelController(("fl",), STEER, DRIVE)
            loops.update({"fl_steer": setpoint}, {"fl_steer": position}, {}, DT)
            assert loops.pids["fl_steer"].error == pytest.approx(
                Angles.wrap(setpoint - position), abs=STEER.deadzone
            )


def test_a_joint_without_stops_still_takes_the_short_way():
    pid = Pid(PidGains(kp=1.0, angular=True))
    pid.update(math.pi - 0.1, -math.pi + 0.1, DT)
    assert pid.error == pytest.approx(-0.2)


def test_the_rate_of_a_joint_with_stops_is_not_wrapped():
    loops = WheelController(("fl",), PidGains(kp=0.0, kd=1.0, d_filter_tau=0.0), DRIVE)
    loops.update({"fl_steer": 0.0}, {"fl_steer": 1.6}, {}, DT)
    out = loops.update({"fl_steer": 0.0}, {"fl_steer": -1.6}, {}, DT)["fl_steer"]
    assert out > 0.0  # it moved the long way, 3.2 rad down: the derivative term pushes up


def test_the_config_sent_to_a_simulator_carries_the_stop_of_the_steering_joints():
    joints = {j["name"]: j for j in WheelController(("fl",), STEER, DRIVE).config()["joints"]}
    assert joints["fl_steer"]["angle_limit"] == pytest.approx(LIMIT)
    assert joints["fl_drive"]["angle_limit"] == 0.0
