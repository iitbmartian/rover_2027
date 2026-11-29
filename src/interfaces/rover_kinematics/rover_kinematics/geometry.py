"""The rover geometry, read from rover_description's rover_kinematics.yaml."""

from dataclasses import dataclass

import yaml

STATIONS = ("FL", "FR", "BL", "BR")


@dataclass(frozen=True)
class Station:
    x: float  # m, forward of the rover centre
    y: float  # m, left of the rover centre
    steer_sign: float
    drive_sign: float


@dataclass(frozen=True)
class Geometry:
    wheel_radius: float  # m
    wheelbase: float  # m
    track: float  # m
    stations: tuple  # Station, in the order of STATIONS
    coupling: dict  # the suspension's closed loop block


def load_geometry(path):
    with open(path) as f:
        rover = yaml.safe_load(f)["rover"]
    stations = tuple(
        Station(w["x"], w["y"], w["steer_sign"], w["drive_sign"])
        for w in (rover["wheels"][name] for name in STATIONS)
    )
    shape = rover["geometry"]
    return Geometry(
        shape["wheel_radius"], shape["wheelbase"], shape["track"], stations, rover["coupling"]
    )
