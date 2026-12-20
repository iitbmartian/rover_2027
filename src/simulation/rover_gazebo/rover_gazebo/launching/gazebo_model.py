"""The xacro arguments that turn the rover's model into the one Gazebo simulates."""

from dataclasses import dataclass
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from rover_motor_model.motor_model import MotorModel
from rover_motor_model.motor_settings import DRIVE_MOTOR, STEER_MOTOR, MotorParams

PACKAGE = "rover_gazebo"


@dataclass(frozen=True)
class GazeboModel:
    """What the model of rover_description is given to run in Gazebo.

    The back EMF of the motors and the damping of the suspension are values of the model, not
    parameters of a node: the simulator applies them inside its physics, without the delay of a
    node.

    GazeboModel.read().arguments("harmonic", "1.0", "false")
    """

    controllers_file: str
    drive_back_emf: float
    steer_back_emf: float
    rocker_damping: float

    @classmethod
    def read(cls, share=None):
        """The values from config/ of rover_gazebo: the adapter's motors, model.yaml and the
        controllers file. `share` is the package's share folder, found by name when empty."""
        config = Path(share or get_package_share_directory(PACKAGE)) / "config"
        adapter = cls._yaml(config / "gazebo_drive.yaml")["gazebo_adapter"]["ros__parameters"]
        damping = float(cls._yaml(config / "model.yaml")["rocker_damping"])
        return cls(
            controllers_file=str(config / "controllers.yaml"),
            drive_back_emf=cls._back_emf(adapter, "drive", DRIVE_MOTOR),
            steer_back_emf=cls._back_emf(adapter, "steer", STEER_MOTOR),
            rocker_damping=damping,
        )

    def arguments(self, gz_version, mass_scale, mesh_collision):
        """The arguments after the model file of the xacro call, as one string.

        gz_version is 'harmonic' or 'fortress', which picks the plugin names of the model.
        """
        return (
            f"sim:={gz_version} mass_scale:={mass_scale} mesh_collision:={mesh_collision}"
            f" controllers_file:={self.controllers_file}"
            f" drive_back_emf:={self.drive_back_emf} steer_back_emf:={self.steer_back_emf}"
            f" rocker_damping:={self.rocker_damping}"
        )

    @staticmethod
    def _yaml(path):
        with open(path, encoding="utf-8") as file:
            return yaml.safe_load(file)

    @staticmethod
    def _back_emf(adapter, name, defaults):
        """The damping of one kind of joint: N^2 kt ke / R of its motor, 0 when switched off."""
        if not adapter.get("back_emf_in_physics", True):
            return 0.0
        motor = MotorParams(**{**vars(defaults), **adapter.get(f"{name}_motor", {})})
        return MotorModel.back_emf_damping(motor)
