"""The wheel stations and shape of the rover."""

from dataclasses import dataclass

from rover_node_kit.values.wheels import WHEELS

STATIONS = tuple(w.upper() for w in WHEELS)  # the key of each wheel in rover_kinematics.yaml


@dataclass(frozen=True)
class Station:
    """One wheel: place, joint signs and joint names.

    Example:
        >>> Station(0.4, 0.3, 1.0, 1.0, "FLE", "FLW").x
        0.4
    """

    x: float  # m, forward of the rover centre
    y: float  # m, left of the rover centre
    steer_sign: float
    drive_sign: float
    steer_joint: str
    drive_joint: str


@dataclass(frozen=True)
class RoverGeometry:
    """The rover's shape, as GeometryLoader reads it (see there for an example)."""

    wheel_radius: float  # m
    wheelbase: float  # m
    track: float  # m
    stations: tuple  # Station, in the order of STATIONS
    coupling: dict  # the suspension's closed loop block
