"""The shared value files of rover_description: motors, encoders, limits and plausibility bounds,
read once."""

import functools
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory

# used for a key that rover_motors.yaml leaves out
PLAUSIBLE_DEFAULTS = {"max_joint_speed": 200.0, "max_joint_angle": 1e9}


@functools.cache
def _read(name):
    path = os.path.join(get_package_share_directory("rover_description"), "config", name)
    with open(path) as f:
        return yaml.safe_load(f)


def rover_motors():
    """{drive_motor, steer_motor, drive_plant, steer_plant, encoders} of rover_motors.yaml."""
    return {k: dict(v) for k, v in _read("rover_motors.yaml")["rover_motors"].items()}


def rover_limits():
    """{max_speed, max_yaw_rate, ...} of rover_limits.yaml."""
    return dict(_read("rover_limits.yaml")["/**"]["ros__parameters"])


@functools.cache
def _plausible():
    found = dict(PLAUSIBLE_DEFAULTS)
    found.update(_read("rover_motors.yaml")["rover_motors"].get("plausible", {}))
    for name, value in found.items():
        if not (isinstance(value, (int, float)) and math.isfinite(value) and value > 0.0):
            raise ValueError(f"rover_motors.yaml: plausible.{name} must be above zero, got {value}")
    return found


def plausible_limits():
    """{max_joint_speed rad/s, max_joint_angle rad}: a reading or setpoint beyond is a fault."""
    return dict(_plausible())
