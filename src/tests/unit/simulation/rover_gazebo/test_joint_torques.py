"""The torque arrays of the effort controllers."""

from types import SimpleNamespace

import pytest
from rover_gazebo.drive.joint_torques import JointTorques
from rover_motor_model.motor_settings import MotorParams

pytestmark = pytest.mark.unit

MAPS = {"fl_steer": SimpleNamespace(cmd_sign=-1), "fl_drive": SimpleNamespace(cmd_sign=1)}


@pytest.mark.parametrize("in_physics, drive", [(True, 61.943784), (False, 0.0)])
def test_the_back_emf_is_taken_here_only_without_it_in_the_physics(in_physics, drive):
    motor = MotorParams()  # 123.89 N m stall torque, 5.347 rad/s with no load
    torques = JointTorques(["fl"], motor, motor, MAPS, in_physics)
    half_speed = motor.no_load_speed / 2.0
    steer, driven = torques.of({"fl_steer": 0.5, "fl_drive": 0.5}, {"fl_drive": half_speed})
    assert steer == pytest.approx([-61.943784])
    assert driven == pytest.approx([drive])
