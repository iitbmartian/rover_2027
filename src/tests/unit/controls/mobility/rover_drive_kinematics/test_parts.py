"""Angles, ramps, steering fold, inverse step and the body fit, each alone."""

import math

import pytest
from rover_drive_kinematics.angles.wrap import Angles
from rover_drive_kinematics.forward.body_fit import BodyFit
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.geometry.rover_geometry import STATIONS
from rover_drive_kinematics.swerve.steer_fold import SteerFold
from rover_drive_kinematics.swerve.swerve_inverse import SwerveInverse
from rover_drive_kinematics.swerve.swerve_limits import SwerveLimits
from rover_node_kit.values.ramp import Ramp

pytestmark = pytest.mark.unit
GEO = GeometryLoader.load(GeometryLoader.default_path())


def test_wrap_takes_the_short_way_and_step_goes_straight_to_the_target():
    assert Angles.wrap(3 * math.pi) == pytest.approx(-math.pi)
    # a steering joint has stops, so a step is by the plain difference, never round the back
    assert Angles.step(3.0, -3.0, 0.1) == pytest.approx(2.9)


def test_ramp_stops_at_the_target():
    assert Ramp.toward(0.0, 1.0, 0.25) == 0.25
    assert Ramp.toward(0.9, 1.0, 0.25) == 1.0
    assert Ramp.toward(0.0, -1.0, 0.25) == -0.25


def test_fold_reverses_a_wheel_instead_of_turning_past_its_limit():
    assert SteerFold.fold(math.pi, 0.0, 1.5) == pytest.approx(0.0)
    assert SteerFold.within(-2.0, 1.5) == -1.5


def test_the_geometry_has_four_stations():
    assert len(GEO.stations) == len(STATIONS) == 4


def test_straight_motion_gives_equal_speeds_that_fit_back():
    inverse = SwerveInverse(GEO, SwerveLimits())
    motion = inverse.body_motion("crab", (0.5, 0.0, 0.3))
    assert motion == (0.5, 0.0, 0.0)
    angles, speeds = inverse.step(motion, [0.0] * 4, 0.02)
    assert angles == [0.0] * 4
    assert BodyFit.solve(GEO, angles, speeds) == pytest.approx((0.5, 0.0, 0.0), abs=1e-9)
