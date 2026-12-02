"""The shared value files of rover_description: motors, encoders and limits, read once."""

import functools
import os

import yaml
from ament_index_python.packages import get_package_share_directory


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
