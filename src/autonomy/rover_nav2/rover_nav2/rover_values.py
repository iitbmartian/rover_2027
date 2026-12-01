"""The rover values Nav2's settings take from rover_description, for the launch file to fill in."""

import os

import yaml
from ament_index_python.packages import get_package_share_directory


def _read(name):
    path = os.path.join(get_package_share_directory("rover_description"), "config", name)
    with open(path) as f:
        return yaml.safe_load(f)


def footprint_polygon(length, width):
    x, y = length / 2, width / 2
    return str([[x, y], [x, -y], [-x, -y], [-x, y]])


def rewrites():
    """{parameter name: value} to write into a Nav2 parameter file."""
    turn_radius = str(_read("rover_limits.yaml")["/**"]["ros__parameters"]["min_turn_radius"])
    footprint = _read("rover_footprint.yaml")["footprint"]
    return {
        "footprint": footprint_polygon(footprint["length"], footprint["width"]),
        "min_turning_r": turn_radius,  # MPPI
        "minimum_turning_radius": turn_radius,  # Smac
    }
