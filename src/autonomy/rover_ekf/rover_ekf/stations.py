"""Which station of the rover geometry each wheel is."""

from dataclasses import replace

import yaml
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.geometry.rover_geometry import STATIONS

WHEELS = {"wheel_fl": "FL", "wheel_fr": "FR", "wheel_rl": "BL", "wheel_rr": "BR"}


def feedback_stations(stations):
    """The same stations as the drive stack's feedback names them, on every target.

    Each adapter has already turned its own names and signs into <wheel>_drive and <wheel>_steer,
    with positive rolling forward and pointing left.
    """
    return {
        wheel: replace(
            station,
            drive_joint=f"{WHEELS[wheel].lower()}_drive",
            steer_joint=f"{WHEELS[wheel].lower()}_steer",
            drive_sign=1.0,
            steer_sign=1.0,
        )
        for wheel, station in stations.items()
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
