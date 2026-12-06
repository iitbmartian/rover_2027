"""The four plain modules against values worked out by hand."""

import math
import random

import numpy as np
import pytest
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.geometry.rover_geometry import Station
from rover_localization_base.body_fit import BodyFit, Sample
from rover_localization_base.gps_covariance import position_covariance
from rover_localization_base.gps_origin import OriginAverage
from rover_localization_base.imu_covariance import orientation_covariance
from rover_localization_base.stations import load_wheels
from rover_localization_base.wheel_split import EncoderSplitter
from rover_localization_base.wheel_velocity import WheelVelocity, twist_covariance

pytestmark = pytest.mark.unit

NAN = float("nan")
JOINTS = [f"{s}{k}_joint" for s in ("FL", "FR", "BL", "BR") for k in "DE"]


class NoNoise:
    """A random source that always draws the mean."""

    def gauss(self, mean, stddev):
        return mean


def test_the_wheels_are_the_four_stations_of_the_geometry():
    radius, wheels = load_wheels(GeometryLoader.default_path())
    assert radius == 0.14985
    assert {w: (s.x, s.y) for w, s in wheels.items()} == {
        "wheel_fl": (0.372365, 0.218),
        "wheel_fr": (0.372365, -0.218),
        "wheel_rl": (-0.372365, 0.218),
        "wheel_rr": (-0.371204, -0.218),
    }
    assert wheels["wheel_rr"].drive_joint == "BRD_joint"


def test_a_geometry_file_that_cannot_be_read_names_the_parameter():
    with pytest.raises(ValueError, match="kinematics_file"):
        load_wheels("/no/such/file.yaml")


@pytest.fixture
def splitter():
    return EncoderSplitter(load_wheels(GeometryLoader.default_path())[1])


def split(splitter, stamp, positions=None, velocities=None):
    positions = [1, 2, 3, 4, 5, 6, 7, 8] if positions is None else positions
    velocities = [10, 20, 30, 40, 50, 60, 70, 80] if velocities is None else velocities
    return splitter.step(JOINTS, positions, velocities, stamp)


def test_each_wheel_gets_its_joints_with_the_signs_of_the_body(splitter):
    out = split(splitter, 1.0)
    # (drive, steer) position and velocity: steer is mirrored everywhere, drive only back right
    assert out["wheel_fl"] == ((1, -2), (10, -20))
    assert out["wheel_fr"] == ((3, -4), (30, -40))
    assert out["wheel_rl"] == ((5, -6), (50, -60))
    assert out["wheel_rr"] == ((-7, -8), (-70, -80))


def test_a_wheel_is_sent_at_most_every_10_ms(splitter):
    assert split(splitter, 1.0)
    assert split(splitter, 1.005) == {}
    assert split(splitter, 1.015)
    assert split(splitter, 1.015) == {}


def test_a_clock_that_jumps_back_does_not_silence_the_wheels(splitter):
    assert split(splitter, 100.0)
    assert len(split(splitter, 0.02)) == 4
    assert len(split(splitter, 0.04)) == 4


def test_without_a_velocity_it_is_the_difference_of_the_positions(splitter):
    split(splitter, 1.0, [1.0] * 8, [])
    out = split(splitter, 1.02, [1.1] * 8, [])
    assert out["wheel_fl"][1] == pytest.approx((5.0, -5.0))


def test_a_missing_joint_drops_its_wheel_and_is_noted(splitter):
    out = splitter.step(JOINTS[1:], [0.0] * 7, [0.0] * 7, 1.0)
    assert sorted(out) == ["wheel_fr", "wheel_rl", "wheel_rr"]
    assert splitter.missing == {"FLD_joint"}


def test_a_wheel_moves_along_its_steering_angle():
    model = WheelVelocity(NoNoise())
    assert model.step(2.0, 0.0, 0.15, 0.0, 0.0, 0.0) == pytest.approx((0.3, 0.0, 0.01, 0.01, 0.0))
    assert model.step(2.0, math.pi / 2, 0.15, 0.0, 0.0, 0.0)[:2] == pytest.approx((0.0, 0.3))
    # a mean of 1 rad/s adds 0.15 m/s, a stddev of 2 rad/s adds (0.3 m/s)^2 of variance along it
    assert model.step(2.0, 0.0, 0.15, 1.0, 2.0, 0.0) == pytest.approx((0.45, 0.0, 0.1, 0.01, 0.0))
    cov = twist_covariance(0.1, 0.2, 0.03)
    assert cov[::7] == [0.1, 0.2, 0.01, 1000.0, 1000.0, 1000.0]
    assert cov[1] == cov[6] == 0.03
    assert sum(1 for v in cov if v) == 8


def test_a_steering_error_moves_the_velocity_across_the_wheel():
    # 0.3 m/s at 45 degrees with 0.1 rad of steering noise: (0.3 * 0.1)^2 = 9e-4 across the wheel,
    # half of it on each axis, and the two axes move against each other
    model = WheelVelocity(NoNoise())
    got = model.step(2.0, math.pi / 4, 0.15, 0.0, 0.0, 0.1)
    assert got == pytest.approx((0.3 * 0.5**0.5, 0.3 * 0.5**0.5, 0.01045, 0.01045, -4.5e-4))
    # straight ahead the steering error is all in vy
    assert model.step(2.0, 0.0, 0.15, 0.0, 0.0, 0.1)[2:] == pytest.approx((0.01, 0.0109, 0.0))
    # a wheel that is not turning has no direction to be wrong about
    assert model.step(0.0, 0.5, 0.15, 0.0, 0.0, 0.1)[2:] == pytest.approx((0.01, 0.01, 0.0))


def test_the_steering_variance_floor_counts_like_steering_noise():
    floor = WheelVelocity(NoNoise(), steer_variance_floor=0.01).step(2.0, 0.0, 0.15, 0, 0, 0)
    noise = WheelVelocity(NoNoise()).step(2.0, 0.0, 0.15, 0.0, 0.0, 0.1)
    assert floor == pytest.approx(noise[:2] + (0.01, 0.0109, 0.0))


def test_the_reported_covariance_is_that_of_the_noisy_velocity():
    # many readings of a wheel at 0.5 rad with noise on the speed and the angle: their sample
    # covariance against the reported one (first order, so the angle noise is small)
    rng = random.Random(7)
    drive, angle, radius, drive_noise, steer_noise = 4.0, 0.5, 0.15, 1.0, 0.05
    model = WheelVelocity(rng, variance_floor=0.0)
    draws = np.array(
        [model.step(drive, angle, radius, 0.0, drive_noise, steer_noise)[:2] for _ in range(40000)]
    )
    sample = np.cov(draws.T)
    reported = WheelVelocity(NoNoise(), variance_floor=0.0).step(
        drive, angle, radius, 0.0, drive_noise, steer_noise
    )
    assert sample[0, 0] == pytest.approx(reported[2], rel=0.05)
    assert sample[1, 1] == pytest.approx(reported[3], rel=0.05)
    assert sample[0, 1] == pytest.approx(reported[4], rel=0.08)


@pytest.mark.parametrize("mean,speed", [(0.5, 0.5), (5.0, 2.0), (-5.0, -2.0)])
def test_noise_mode_replaces_the_speed_within_2_m_per_s(mean, speed):
    model = WheelVelocity(NoNoise())
    assert model.set_noise_mode(True, mean, 0.1) is None
    assert model.step(7.0, 0.0, 0.15, 0.0, 0.0, 0.0) == pytest.approx((speed, 0.0, 0.02, 0.01, 0.0))


@pytest.mark.parametrize("mean,stddev", [(NAN, 0.1), (0.0, NAN), (float("inf"), 0.0), (0.0, -0.1)])
def test_bad_noise_mode_values_are_refused_and_nothing_changes(mean, stddev):
    model = WheelVelocity(NoNoise())
    assert model.set_noise_mode(True, mean, stddev)
    assert model.noise_mode is None
    model.set_noise_mode(True, 0.5, 0.0)
    assert model.set_noise_mode(True, mean, stddev)
    assert model.noise_mode == (0.5, 0.0)


def test_noise_mode_can_always_be_switched_off():
    model = WheelVelocity(NoNoise())
    model.set_noise_mode(True, 0.5, 0.0)
    assert model.set_noise_mode(False, NAN, -1.0) is None
    assert model.noise_mode is None


# a rover with wheels at x = +-0.5 and y = +-0.25 m
CORNERS = {"a": (0.5, 0.25), "b": (0.5, -0.25), "c": (-0.5, 0.25), "d": (-0.5, -0.25)}


def corner_fit():
    return BodyFit({w: Station(x, y, 1.0, 1.0, "", "") for w, (x, y) in CORNERS.items()})


def feed(fit, vx, vy, wz, stamp=1.0, received=1.0, wheels=CORNERS, var=0.01):
    for wheel in wheels:
        x, y = CORNERS[wheel]
        fit.add(wheel, Sample(vx - wz * y, vy + wz * x, var, var, stamp, received))


@pytest.mark.parametrize("motion", [(1.0, 0.0, 0.0), (0.3, 0.4, 0.0), (0.2, -0.3, 0.8)])
def test_the_fit_recovers_the_body_velocity(motion):
    fit = corner_fit()
    feed(fit, *motion)
    body = fit.step(1.0)
    assert (body.vx, body.vy, body.wz) == pytest.approx(motion)
    # wheel variance 0.01 over (4, 4, sum of x^2 + y^2 = 1.25)
    assert body.covariance[::7] == pytest.approx([0.0025, 0.0025, 1000.0, 1000.0, 1000.0, 0.008])


def test_nothing_new_means_no_new_body_velocity():
    fit = corner_fit()
    feed(fit, 1.0, 0.0, 0.0)
    assert fit.step(1.0)
    assert fit.step(1.02) is None
    feed(fit, 1.0, 0.0, 0.0, stamp=1.04, received=1.04, wheels="a")
    assert fit.step(1.04)


def test_samples_older_than_100_ms_on_the_node_clock_are_lost_input():
    fit = corner_fit()
    assert fit.silent(0.0) == ["a", "b", "c", "d"]
    feed(fit, 1.0, 0.0, 0.0)
    assert fit.silent(1.09) == []
    assert fit.silent(1.2) == ["a", "b", "c", "d"]
    assert fit.step(1.2) is None
    # three wheels go on, one stays quiet
    feed(fit, 1.0, 0.0, 0.0, stamp=1.2, received=1.2, wheels="abc")
    assert fit.silent(1.2) == ["d"]
    assert fit.step(1.2) is None
    # after the clock jumped back, old samples do not count
    assert fit.silent(0.5) == ["a", "b", "c", "d"]


@pytest.mark.parametrize("stamp_of_d,published", [(0.91, True), (0.8, False)])
def test_the_stamps_of_the_wheels_must_be_within_100_ms(stamp_of_d, published):
    fit = corner_fit()
    feed(fit, 1.0, 0.0, 0.0, wheels="abc")
    feed(fit, 1.0, 0.0, 0.0, stamp=stamp_of_d, wheels="d")
    body = fit.step(1.0)
    assert (body is not None) is published
    assert body is None or body.newest == "a"


def test_a_wheel_that_is_not_finite_gives_no_fit():
    fit = corner_fit()
    feed(fit, 1.0, 0.0, 0.0)
    fit.add("a", Sample(NAN, 0.0, 0.01, 0.01, 1.0, 1.0))
    assert fit.step(1.0) is None


def test_an_imu_without_orientation_stays_marked():
    assert orientation_covariance([-1.0] + [0.0] * 8) == [-1.0] + [0.0] * 8
    assert orientation_covariance([7.0] * 9) == [0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.05]


def test_a_fix_without_a_covariance_gets_the_given_variances():
    covariance, kind = position_covariance([0.0] * 9, 0, horizontal=0.3, vertical=2.0)
    assert covariance == [0.3, 0.0, 0.0, 0.0, 0.3, 0.0, 0.0, 0.0, 2.0]
    assert kind == 2  # diagonal, known


@pytest.mark.parametrize("kind", [1, 2, 3])
def test_a_covariance_sent_by_the_receiver_is_passed_on(kind):
    received = [float(i) for i in range(9)]
    assert position_covariance(received, kind) == (received, kind)


def test_the_origin_is_the_mean_of_the_first_usable_fixes():
    origin = OriginAverage(3)
    assert origin.add(10.0, 3.0, 100.0) is None
    assert origin.add(float("nan"), 3.0, 100.0) is None  # does not count
    assert origin.add(50.0, 50.0, 0.0, usable=False) is None  # neither does one without a fix
    assert origin.add(10.2, 3.2, 101.0) is None
    assert origin.add(10.1, 3.1, 102.0) == pytest.approx((10.1, 3.1, 101.0))
    assert origin.done and origin.add(0.0, 0.0, 0.0) is None


def test_the_origin_across_the_date_line_and_without_averaging():
    origin = OriginAverage(2)
    origin.add(0.0, 179.9, 0.0)
    assert abs(origin.add(0.0, -179.9, 0.0)[1]) == pytest.approx(180.0)
    assert OriginAverage(1).done
    with pytest.raises(ValueError, match="origin_fixes"):
        OriginAverage(0)
