"""The torque arrays of the effort controllers."""

from types import SimpleNamespace

import pytest
from rover_drive_adapter.motor.motor_settings import MotorParams
from rover_gazebo.drive.joint_torques import JointTorques

pytestmark = pytest.mark.unit

MAPS = {"fl_steer": SimpleNamespace(cmd_sign=-1), "fl_drive": SimpleNamespace(cmd_sign=1)}


@pytest.mark.parametrize("in_physics, drive", [(True, 36.0), (False, 0.0)])
def test_the_back_emf_is_taken_here_only_without_it_in_the_physics(in_physics, drive):
    motor = MotorParams()  # 72 N m stall torque, 16 rad/s with no load
    torques = JointTorques(["fl"], motor, motor, MAPS, in_physics)
    steer, driven = torques.of({"fl_steer": 0.5, "fl_drive": 0.5}, {"fl_drive": 8.0})
    assert steer == pytest.approx([-36.0])
    assert driven == pytest.approx([drive])
