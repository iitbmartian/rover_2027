"""Rover geometry and suspension couplings from rover_description's data file. No ROS import."""

from dataclasses import dataclass

import yaml

from rover_gazebo.kinematics import Station

BASE_FRAME = "base_footprint"  # the frame cmd_vel is stamped in
STATIONS = ("FL", "FR", "BL", "BR")  # the order of every four-wheel array in this package
ROCKER_ORDER = ("FLS_joint", "BLS_joint", "BRS_joint", "FRS_joint")  # effort controller order
STEER_JOINTS = ("FLE_joint", "FRE_joint", "BLE_joint", "BRE_joint")
WHEEL_JOINTS = ("FLD_joint", "FRD_joint", "BLD_joint", "BRD_joint")


@dataclass
class Geometry:
    stations: list
    wheel_radius: float
    wheelbase: float
    track: float
    constraints: list  # (joint_a, joint_b, ratio), meaning a - ratio * b = rest


def load_geometry(path):
    with open(path) as fh:
        rover = yaml.safe_load(fh)["rover"]
    wheels = [rover["wheels"][name] for name in STATIONS]
    stations = [Station(w["x"], w["y"], w["steer_sign"], w["drive_sign"]) for w in wheels]
    four_bar = rover["coupling"]["four_bar"]
    first, second = rover["coupling"]["differential"]["joints"]
    constraints = [
        (four_bar["left"]["rear"], four_bar["left"]["front"], four_bar["left"]["ratio"]),
        (four_bar["right"]["rear"], four_bar["right"]["front"], four_bar["right"]["ratio"]),
        (first, second, -1.0),  # the differential: the two rear rockers sum to a constant
    ]
    geometry = rover["geometry"]
    return Geometry(
        stations, geometry["wheel_radius"], geometry["wheelbase"], geometry["track"], constraints
    )
