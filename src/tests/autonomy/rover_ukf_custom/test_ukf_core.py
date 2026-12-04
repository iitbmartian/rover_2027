"""The UKF core: against the Kalman filter where both are exact, against sampling where they are
not, and what it does with trouble."""

import numpy as np
import pytest
from rover_ukf_custom.model import N, propagate, propagate_many
from rover_ukf_custom.ukf_core import Source, UkfCore, square_root, unscented_prediction, weights

pytestmark = pytest.mark.unit

VX = Source("vx", (6,))
YAW = Source("yaw", (5,))
P0 = [0.01] * N


def core(**kwargs):
    return UkfCore(P0, planar=False, **kwargs)


@pytest.mark.parametrize("alpha,kappa", [(1.0, 0.0), (0.5, 0.0), (0.001, 0.0), (1.0, 2.0)])
def test_the_weights_of_the_mean_sum_to_one(alpha, kappa):
    spread, mean, covariance = weights(6, alpha, 2.0, kappa)
    assert spread == pytest.approx(alpha**2 * (6 + kappa))
    assert mean.sum() == pytest.approx(1.0, abs=1e-6)
    assert len(mean) == len(covariance) == 13


def test_with_the_default_constants_no_weight_is_negative():
    _, mean, covariance = weights(12, 1.0, 2.0, 0.0)
    assert mean.min() >= 0.0 and covariance.min() >= 0.0


@pytest.mark.parametrize("alpha,kappa", [(0.0, 0.0), (-1.0, 0.0), (1.0, -6.0), (np.nan, 0.0)])
def test_constants_without_sigma_points_are_refused(alpha, kappa):
    with pytest.raises(ValueError, match="alpha"):
        weights(6, alpha, 2.0, kappa)


def test_for_a_linear_model_the_prediction_is_that_of_the_kalman_filter():
    rng = np.random.default_rng(1)
    a = rng.normal(size=(4, 4))
    p = a @ a.T + np.eye(4)
    f = rng.normal(size=(4, 4))
    x = rng.normal(size=4)
    for alpha in (1.0, 0.3):
        spread, wm, wc = weights(4, alpha, 2.0, 0.0)
        mean, covariance, repaired = unscented_prediction(
            x, p, lambda points: points @ f.T, spread, wm, wc
        )
        assert mean == pytest.approx(f @ x)
        assert covariance == pytest.approx(f @ p @ f.T)
        assert not repaired


def test_an_uncertain_heading_shortens_the_mean_motion_as_it_should():
    # the mean of v cos(yaw) over a normal yaw is v exp(-var / 2), which a linearised filter misses
    c = core()
    c.x[6] = 1.0
    c.P = np.eye(N) * 1e-12
    c.P[5, 5] = 0.04
    c.predict(1.0, np.zeros(N))
    assert c.x[0] == pytest.approx(np.exp(-0.02), abs=1e-3)


def test_moving_all_points_at_once_is_moving_each():
    rng = np.random.default_rng(5)
    points = rng.normal(0.0, 1.0, (40, N))
    points[0, 4] = np.pi / 2  # where the Euler rates are held finite
    each = np.array([propagate(point, 0.02) for point in points])
    assert propagate_many(points, 0.02) == pytest.approx(each)


def test_a_correction_is_the_kalman_gain():
    c = core()
    info = c.update(VX, [1.0], np.array([[0.03]]))
    assert c.x[6] == pytest.approx(0.25)
    assert c.P[6, 6] == pytest.approx(0.01 * 0.03 / 0.04)
    assert info.mahalanobis == pytest.approx(1.0 / 0.04) and not info.gated


def test_a_prediction_adds_the_process_noise_and_moves_the_state():
    c = core()
    c.x[6] = 1.0
    c.P = np.eye(N) * 1e-9
    c.predict(0.5, np.full(N, 0.001))
    assert c.x[0] == pytest.approx(0.5)
    assert c.P[6, 6] == pytest.approx(0.001)


def test_a_heading_across_pi_is_predicted_and_corrected_the_short_way():
    c = core()
    c.x[5], c.x[11] = np.pi - 0.01, 1.0
    c.predict(0.02, np.zeros(N))
    assert c.x[5] == pytest.approx(-np.pi + 0.01, abs=1e-3)  # the tilt is uncertain, so not exact
    assert c.P[5, 5] < 0.02  # points on both sides of pi did not spread the covariance
    info = c.update(YAW, [np.pi - 0.01], np.array([[0.01]]))
    assert info.innovation == pytest.approx([-0.02], abs=1e-4)


def test_two_d_mode_holds_the_flat_states_and_spreads_no_points_for_them():
    c = UkfCore(P0, planar=True)
    assert len(c.free) == 6 and len(c.mean_weights) == 13
    c.x[6] = 1.0
    c.predict(0.1, np.full(N, 0.01))
    assert np.all(c.x[[2, 3, 4, 8, 9, 10]] == 0.0) and np.all(c.P[2] == 0.0)
    assert c.repairs == 0


@pytest.mark.parametrize("planar", [True, False])
@pytest.mark.parametrize("yaw_noise", [0.001, 1.0])
def test_a_long_run_stays_a_number_and_positive_definite(planar, yaw_noise):
    # the case that turns robot_localization's UKF into NaN: a heading nothing measures
    rng = np.random.default_rng(3)
    c = UkfCore([1e-9] * N, planar=planar)
    q = np.full(N, 0.05)
    q[5] = yaw_noise
    rates = Source("rates", (9, 10, 11))
    tilt = Source("tilt", (3, 4))
    for _ in range(3000):
        c.predict(0.02, q * 0.02)
        c.update(VX, [0.5 + rng.normal(0, 0.1)], np.array([[0.01]]))
        c.update(rates, rng.normal(0, 0.05, 3), np.eye(3) * 0.01)
        c.update(tilt, rng.normal(0, 0.01, 2), np.eye(2) * 0.1)
    assert np.all(np.isfinite(c.x)) and np.all(np.isfinite(c.P))
    values = np.linalg.eigvalsh(c.P[np.ix_(c.free, c.free)])
    assert values[0] > 0.0 and c.resets == 0


def test_a_covariance_without_a_square_root_is_repaired_and_counted():
    root, repaired = square_root(np.array([[1.0, 2.0], [2.0, 1.0]]))
    assert repaired and np.all(np.isfinite(root))
    assert np.linalg.eigvalsh(root @ root.T)[0] >= 0.0
    c = core()
    c.P[6, 6] = -1.0
    c.predict(0.02, np.full(N, 0.001))
    assert c.repairs == 1 and np.all(np.isfinite(c.x))


@pytest.mark.parametrize("value", [np.nan, np.inf])
def test_a_measurement_that_is_not_finite_is_refused(value):
    c = core()
    before = c.x.copy()
    assert c.update(VX, [value], np.array([[0.01]])).gated
    assert np.array_equal(c.x, before) and c.skipped == 1


def test_an_outlier_is_refused():
    c = core(gate_probability=0.99)
    assert c.update(VX, [100.0], np.array([[0.01]])).gated
    assert not c.update(VX, [0.1], np.array([[0.01]])).gated
    assert core().threshold(1) == np.inf


def test_a_model_that_gives_no_number_starts_the_covariance_again():
    c = core(model=lambda x, dt: propagate_many(x, dt) * np.nan)
    c.predict(0.02, np.zeros(N))
    assert c.resets >= 1 and np.all(np.isfinite(c.x)) and np.all(np.isfinite(c.P))


def test_a_covariance_grown_beyond_use_starts_again():
    c = core(max_trace=1.0)
    c.predict(0.02, np.full(N, 1.0))
    assert c.resets == 1 and c.P == pytest.approx(np.diag(P0))


@pytest.mark.parametrize("p0", [[0.01] * 11, [0.01] * 11 + [0.0], [0.01] * 11 + [np.nan]])
def test_a_start_covariance_that_is_not_usable_is_refused(p0):
    with pytest.raises(ValueError, match="p0_diag"):
        UkfCore(p0)
