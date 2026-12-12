"""The shared value files: motors, encoders, footprint and plausibility bounds of rover_description,
and the limits of configs/mobility (found through rover_configs), read once."""

import functools
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles

# used for a key that rover_motors.yaml leaves out
PLAUSIBLE_DEFAULTS = {"max_joint_speed": 200.0, "max_joint_angle": 1e9}


class RoverValues:
    """Copies of the shared value files. Each call returns a dict the caller may change.

    Example:
        top_speed = RoverValues.limits()["max_speed"]
    """

    @staticmethod
    def motors():
        """{drive_motor, steer_motor, encoders} of rover_motors.yaml."""
        motors = RoverValues._read("rover_motors.yaml")["rover_motors"]
        return {k: dict(v) for k, v in motors.items()}

    @staticmethod
    def footprint():
        """{length, width} in m of the footprint in rover_footprint.yaml."""
        return dict(RoverValues._read("rover_footprint.yaml")["footprint"])

    @staticmethod
    def limits():
        """{max_speed, max_yaw_rate, ...} of configs/mobility/limits.yaml."""
        return dict(RoverValues._limits()["/**"]["ros__parameters"])

    @staticmethod
    def plausible_limits():
        """{max_joint_speed rad/s, max_joint_angle rad}: a reading or setpoint beyond is a fault."""
        return dict(RoverValues._plausible())

    @staticmethod
    @functools.cache
    def _read(name):
        path = os.path.join(get_package_share_directory("rover_description"), "config", name)
        with open(path) as f:
            return yaml.safe_load(f)

    @staticmethod
    @functools.cache
    def _limits():
        with open(ConfigFiles().path("mobility/limits.yaml")) as f:
            return yaml.safe_load(f)

    @staticmethod
    @functools.cache
    def _plausible():
        found = dict(PLAUSIBLE_DEFAULTS)
        found.update(RoverValues._read("rover_motors.yaml")["rover_motors"].get("plausible", {}))
        for name, value in found.items():
            if not (isinstance(value, int | float) and math.isfinite(value) and value > 0.0):
                raise ValueError(
                    f"rover_motors.yaml: plausible.{name} must be above zero, got {value}"
                )
        return found
