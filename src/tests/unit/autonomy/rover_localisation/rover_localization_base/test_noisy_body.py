"""NoisyBodyFit: the noise of the wheels put through the fit of the drive stack."""

import math
from types import SimpleNamespace

import pytest
from rover_drive_kinematics.forward.body_fit import BodyFit
from rover_localization_base.noisy_body import NoisyBodyFit

pytestmark = pytest.mark.unit

GEOMETRY = SimpleNamespace(
    wheel_radius=0.15,
    stations=(
        SimpleNamespace(x=0.5, y=0.4),
        SimpleNamespace(x=0.5, y=-0.4),
        SimpleNamespace(x=-0.5, y=0.4),
        SimpleNamespace(x=-0.5, y=-0.4),
    ),
)
FLOOR = (0.01, 0.01, 0.02)
STRAIGHT = ([0.0] * 4, [2.0] * 4)


def fit(speed=0.0, steer=0.0, mean=0.0, seed=1):
    return NoisyBodyFit(GEOMETRY, mean, speed, steer, FLOOR, seed)


def test_without_noise_it_is_the_fit_of_the_drive_stack_and_the_floor():
    motion, variance = fit().solve(*STRAIGHT)
    assert motion == pytest.approx(BodyFit.solve(GEOMETRY, *STRAIGHT))
    assert variance == pytest.approx(FLOOR)


def test_noise_moves_the_velocity_and_a_seed_repeats_it():
    first = fit(speed=3.0).solve(*STRAIGHT)[0]
    assert first != pytest.approx(BodyFit.solve(GEOMETRY, *STRAIGHT), abs=1e-6)
    assert fit(speed=3.0).solve(*STRAIGHT)[0] == first


def test_a_mean_of_the_noise_shifts_the_speed_of_every_wheel():
    motion, _ = fit(mean=1.0).solve(*STRAIGHT)
    assert motion[0] == pytest.approx(3.0 * 0.15)


def test_the_variance_grows_with_the_noise_and_matches_what_the_fit_scatters():
    small, large = fit(speed=1.0).variance(*STRAIGHT), fit(speed=3.0).variance(*STRAIGHT)
    # driving straight, the drive rate noise is along x: it shows in vx and in the turn, not in vy
    for axis in (0, 2):
        assert large[axis] > small[axis] > FLOOR[axis]
    noisy = fit(speed=3.0, seed=7)
    samples = [noisy.solve(*STRAIGHT)[0][0] for _ in range(4000)]
    mean = sum(samples) / len(samples)
    spread = sum((s - mean) ** 2 for s in samples) / len(samples)
    assert spread == pytest.approx(large[0] - FLOOR[0], rel=0.1)


def test_steering_noise_counts_with_the_speed():
    still = fit(steer=0.1).variance([0.0] * 4, [0.0] * 4)
    moving = fit(steer=0.1).variance([0.5] * 4, [4.0] * 4)
    assert still == pytest.approx(FLOOR)
    assert moving[1] > FLOOR[1]


@pytest.mark.parametrize("speed,steer", [(-1.0, 0.0), (0.0, -0.1), (math.nan, 0.0)])
def test_a_noise_that_cannot_be_one_is_refused(speed, steer):
    with pytest.raises(ValueError):
        fit(speed=speed, steer=steer)
