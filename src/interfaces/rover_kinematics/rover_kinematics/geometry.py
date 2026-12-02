"""The rover geometry, read from rover_description's rover_kinematics.yaml."""

import os
from dataclasses import dataclass

import yaml
from ament_index_python.packages import get_package_share_directory
from rover_ros_utils.wheels import WHEELS

STATIONS = tuple(w.upper() for w in WHEELS)  # the key of each wheel in rover_kinematics.yaml


@dataclass(frozen=True)
class Station:
    x: float  # m, forward of the rover centre
    y: float  # m, left of the rover centre
    steer_sign: float
    drive_sign: float
    steer_joint: str
    drive_joint: str


@dataclass(frozen=True)
class Geometry:
    wheel_radius: float  # m
    wheelbase: float  # m
    track: float  # m
    stations: tuple  # Station, in the order of STATIONS
    coupling: dict  # the suspension's closed loop block


def default_path():
    """The geometry file of rover_description."""
    share = get_package_share_directory("rover_description")
    return os.path.join(share, "config", "rover_kinematics.yaml")


def load_geometry(path):
    with open(path) as f:
        rover = yaml.safe_load(f)["rover"]
    stations = tuple(
        Station(
            w["x"],
            w["y"],
            w["steer_sign"],
            w["drive_sign"],
            w["steer_joint"],
            w["drive_joint"],
        )
        for w in (rover["wheels"][name] for name in STATIONS)
    )
    shape = rover["geometry"]
    return Geometry(
        shape["wheel_radius"], shape["wheelbase"], shape["track"], stations, rover["coupling"]
    )
