"""The rover geometry, read from rover_description's rover_kinematics.yaml."""

import os

import yaml
from ament_index_python.packages import get_package_share_directory

from rover_drive_kinematics.geometry.rover_geometry import STATIONS, RoverGeometry, Station


class GeometryLoader:
    """Reads a RoverGeometry. Holds no state.

    Example:
        geometry = GeometryLoader.load(GeometryLoader.default_path())
    """

    @staticmethod
    def default_path():
        """The geometry file of rover_description."""
        share = get_package_share_directory("rover_description")
        return os.path.join(share, "config", "rover_kinematics.yaml")

    @staticmethod
    def load(path):
        """The RoverGeometry of the file at path."""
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
        return RoverGeometry(
            shape["wheel_radius"], shape["wheelbase"], shape["track"], stations, rover["coupling"]
        )
