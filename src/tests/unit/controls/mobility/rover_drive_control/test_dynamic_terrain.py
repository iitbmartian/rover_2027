"""Terrain: IMU and wheels turned into a slope duty, a learnt slope gain and ground speeds."""

import dataclasses
import math

import pytest
from dynamic_cases import CALIBRATOR, ESTIMATOR, SLIP, TERM, replaced
from rover_drive_control.dynamic.load.vector3 import G
from rover_drive_control.dynamic.terrain import Terrain
from rover_drive_kinematics.geometry.rover_geometry import RoverGeometry, Station

pytestmark = pytest.mark.unit
WHEELS = ("fl", "fr", "bl", "br")
PLACES = ((0.37, 0.22), (0.37, -0.22), (-0.37, 0.22), (-0.37, -0.22))
GEOMETRY = RoverGeometry(
    0.15, 0.74, 0.44, tuple(Station(x, y, 1.0, 1.0, "s", "d") for x, y in PLACES), {}
)


@dataclasses.dataclass(frozen=True)
class Settings:
    parts: dict
    slope_estimator: object = ESTIMATOR
    slope_term: object = replaced(TERM, k_slope=0.5, rate_limit=0.0, deadband=0.0, max_duty=1.0)  # noqa: RUF009
    slope_calibrator: object = CALIBRATOR
    slip: object = SLIP


PARTS = dict(slope_term=True, slip=True)
STILL_POS = {f"{w}_steer": 0.0 for w in WHEELS}
STILL_VEL = {f"{w}_drive": 0.0 for w in WHEELS}


def nose_up(deg):
    p = -math.radians(deg)
    return (0.0, 0.0, 0.0), (-G * math.sin(p), 0.0, G * math.cos(p))


def test_the_slope_duty_pushes_uphill_and_fades_when_the_imu_goes_quiet():
    terrain = Terrain(Settings(PARTS), GEOMETRY, WHEELS)
    for k in range(300):
        terrain.imu(k * 0.01, *nose_up(15), STILL_POS, STILL_VEL, {}, now=k * 0.01)
    duty = terrain.slope(3.0, STILL_POS, 0.01)
    assert all(abs(u - 0.5 * math.sin(math.radians(15))) < 0.01 for u in duty.values())
    assert set(duty) == {f"{w}_drive" for w in WHEELS}
    assert all(u == 0.0 for u in terrain.slope(3.5, STILL_POS, 0.01).values())  # 0.5 s old


def test_without_the_slope_term_there_is_no_duty():
    terrain = Terrain(Settings(dict(slope_term=False, slip=True)), GEOMETRY, WHEELS)
    assert terrain.slope(0.0, STILL_POS, 0.01) == {} and terrain.calibrator is None


def test_ground_speeds_come_from_the_slip_detector():
    terrain = Terrain(Settings(PARTS), GEOMETRY, WHEELS)
    vel = {f"{w}_drive": 2.0 for w in WHEELS}
    ground = {}
    for k in range(5):
        ground = terrain.imu(k * 0.01, (0.0, 0.0, 0.0), (0.0, 0.0, G), STILL_POS, vel, {})
    assert ground and all(abs(v - 2.0) < 1e-6 for v in ground.values())


@pytest.mark.parametrize("gap", [0.0, -0.01, 0.6, math.nan])
def test_a_sample_too_close_too_late_or_out_of_order_is_skipped(gap):
    terrain = Terrain(Settings(PARTS), GEOMETRY, WHEELS)
    terrain.imu(1.0, *nose_up(0), STILL_POS, STILL_VEL, {})
    g = terrain.estimator.g
    assert terrain.imu(1.0 + gap, *nose_up(20), STILL_POS, STILL_VEL, {}) == {}
    assert terrain.estimator.g == g


def test_a_learnt_slope_gain_is_applied_only_once_the_rover_moves():
    terrain = Terrain(Settings(PARTS), GEOMETRY, WHEELS)
    parked = {f"{w}_drive": 0.0 for w in WHEELS}
    duty = {f"{w}_drive": 0.8 * math.sin(math.radians(15)) for w in WHEELS}  # true k 0.8
    for k in range(500):
        terrain.imu(k * 0.01, *nose_up(15), STILL_POS, STILL_VEL, parked)
        terrain.learn(0.01, parked, STILL_POS, duty)
    assert terrain.pending and terrain.term.k_slope == 0.5
    terrain.learn(0.01, {f"{w}_drive": 1.0 for w in WHEELS}, STILL_POS, duty)
    assert terrain.term.k_slope > 0.5 and terrain.learned


def test_the_estimate_does_not_start_on_a_drop_or_an_impact():
    from rover_drive_control.dynamic.load.slope_estimator import SlopeEstimator

    est = SlopeEstimator(ESTIMATOR)
    est.update(0.01, (0, 0, 0), (0.0, 0.0, 3.0), v_body=(0.0, 0.0))  # landing: |f| far from G
    assert not est.ready
    est.update(0.01, (0, 0, 0), (0.0, 0.0, G), v_body=(0.0, 0.0))  # at rest
    assert est.ready
