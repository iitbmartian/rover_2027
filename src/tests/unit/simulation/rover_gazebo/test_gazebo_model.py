"""The xacro arguments that make the model of rover_description the one Gazebo simulates."""

import pytest
from rover_gazebo.launching.gazebo_model import GazeboModel
from rover_motor_model.motor_model import MotorModel
from rover_motor_model.motor_settings import DRIVE_MOTOR

pytestmark = pytest.mark.unit


def share(tmp_path, adapter, damping=0.0):
    """A share folder of rover_gazebo with these settings."""
    config = tmp_path / "config"
    config.mkdir()
    (config / "gazebo_drive.yaml").write_text(f"gazebo_adapter:\n  ros__parameters:\n{adapter}")
    (config / "model.yaml").write_text(f"rocker_damping: {damping}\n")
    return tmp_path


def test_the_model_gets_the_back_emf_of_the_motors_in_the_settings_file(tmp_path):
    adapter = "    drive_motor: {gear_ratio: 50.0, resistance: 0.5}\n"
    model = GazeboModel.read(share(tmp_path, adapter))
    # N^2 kt ke / R, with the default motors where the file says nothing
    assert (model.drive_back_emf, model.steer_back_emf) == pytest.approx([0.325703, 27.251033])
    motor = DRIVE_MOTOR
    assert MotorModel.torque(motor, 0.0, 1.0) == pytest.approx(-MotorModel.back_emf_damping(motor))


def test_the_back_emf_can_be_left_to_the_adapter(tmp_path):
    model = GazeboModel.read(share(tmp_path, "    back_emf_in_physics: false\n"))
    assert (model.drive_back_emf, model.steer_back_emf) == (0.0, 0.0)


def test_the_call_is_the_one_sim_launch_made_before(tmp_path):
    adapter = "    back_emf_in_physics: false\n"
    model = GazeboModel.read(share(tmp_path, adapter, damping=3))
    config = tmp_path / "config"
    assert model.arguments("harmonic", "1.0", "false") == (
        "sim:=harmonic mass_scale:=1.0 mesh_collision:=false"
        f" controllers_file:={config / 'controllers.yaml'}"
        " drive_back_emf:=0.0 steer_back_emf:=0.0 rocker_damping:=3.0"
    )


def test_the_installed_files_are_readable():
    model = GazeboModel.read()
    assert model.controllers_file.endswith("controllers.yaml")
    assert model.drive_back_emf > 0.0
