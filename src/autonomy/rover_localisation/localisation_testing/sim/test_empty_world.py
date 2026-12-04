"""The filters against the truth in empty_world.sdf, one test per sensor setup.

Flat ground inside walls: no slip beyond the tyres', no terrain.
"""

import pytest

pytestmark = [pytest.mark.sim, pytest.mark.limit(600)]

WORLD = "empty_world"


def test_wheels(compare):
    compare(WORLD, "wheels")


def test_wheels_imu(compare):
    compare(WORLD, "wheels_imu")


def test_wheels_imu_gps(compare):
    compare(WORLD, "wheels_imu_gps")


def test_noisy_wheels(compare):
    compare(WORLD, "noisy_wheels")


def test_noisy_wheels_imu(compare):
    compare(WORLD, "noisy_wheels_imu")


def test_noisy_wheels_imu_gps(compare):
    compare(WORLD, "noisy_wheels_imu_gps")
