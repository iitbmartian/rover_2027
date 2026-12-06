"""The filters against the truth in marsyard.sdf, one test per sensor setup.

The rock yard, driven in its clear middle. Runs differ more than on flat ground.
"""

import pytest

pytestmark = [pytest.mark.sim, pytest.mark.limit(600)]

WORLD = "marsyard"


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
