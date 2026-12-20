"""Which station of the rover geometry each wheel is."""

from dataclasses import dataclass

import yaml
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.geometry.rover_geometry import STATIONS

WHEELS = {"wheel_fl": "FL", "wheel_fr": "FR", "wheel_rl": "BL", "wheel_rr": "BR"}


@dataclass(frozen=True)
class WheelJoints:
    """The two joints of a wheel in mobility/joint_states.

    Example:
        >>> WheelJoints("fl_drive", "fl_steer").steer_joint
        'fl_steer'
    """

    drive_joint: str
    steer_joint: str


def feedback_joints(stations):
    """{wheel: WheelJoints} as mobility/joint_states names them, on every target.

    Positive rolls forward and points left on every target, so there is no sign to apply.
    """
    return {
        wheel: WheelJoints(f"{WHEELS[wheel].lower()}_drive", f"{WHEELS[wheel].lower()}_steer")
        for wheel in stations
    }


def load_wheels(path):
    """Return (wheel radius, {wheel: Station}) from the geometry file."""
    try:
        geometry = GeometryLoader.load(path)
    except (OSError, KeyError, TypeError, yaml.YAMLError) as why:
        raise ValueError(f"parameter kinematics_file: cannot use {path}: {why!r}") from why
    return geometry.wheel_radius, {
        wheel: geometry.stations[STATIONS.index(station)] for wheel, station in WHEELS.items()
    }
