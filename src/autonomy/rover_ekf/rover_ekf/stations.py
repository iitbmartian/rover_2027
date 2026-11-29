"""Which station of the rover geometry each wheel is."""

import yaml
from rover_kinematics.geometry import STATIONS, load_geometry

WHEELS = {"wheel_fl": "FL", "wheel_fr": "FR", "wheel_rl": "BL", "wheel_rr": "BR"}


def load_wheels(path):
    """Return (wheel radius, {wheel: Station}) from the geometry file."""
    try:
        geometry = load_geometry(path)
    except (OSError, KeyError, TypeError, yaml.YAMLError) as why:
        raise ValueError(f"parameter kinematics_file: cannot use {path}: {why!r}") from why
    return geometry.wheel_radius, {
        wheel: geometry.stations[STATIONS.index(station)] for wheel, station in WHEELS.items()
    }
