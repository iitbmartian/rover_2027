"""The EKF core: the update against the textbook values, and what it refuses."""

import numpy as np
import pytest
from rover_aekf_paper.ekf_core import EkfCore, Source, positive_definite
from rover_aekf_paper.model import N

pytestmark = pytest.mark.unit

VX = Source("vx", (6,))
YAW = Source("yaw", (5,))
P0 = [0.01] * N


def core(**kwargs):
    return EkfCore(P0, planar=False, **kwargs)


def test_a_scalar_update_is_the_kalman_gain():
    c = core()
    info = c.update(VX, [1.0], np.array([[0.03]]))
    # K = P / (P + R) = 0.01 / 0.04: a quarter of the way, and the variance P R / (P + R)
    assert c.x[6] == pytest.approx(0.25)
    assert c.P[6, 6] == pytest.approx(0.01 * 0.03 / 0.04)
    assert info.gain[6, 0] == pytest.approx(0.25)
    assert info.innovation == pytest.approx([1.0])
    assert info.residual == pytest.approx([0.75])
    assert info.mahalanobis == pytest.approx(1.0 / 0.04)
    assert not info.gated


def test_a_prediction_adds_the_process_noise_and_moves_the_state():
    c = core()
    c.x[6] = 1.0
    c.predict(0.5, np.full(N, 0.001))
    assert c.x[0] == pytest.approx(0.5)
    assert c.P[6, 6] == pytest.approx(0.01 + 0.001)
    assert c.P == pytest.approx(c.P.T)
    assert np.allclose(c.previous_posterior, np.diag(P0))


def test_the_covariance_stays_symmetric_and_positive_definite_over_many_steps():
    rng = np.random.default_rng(3)
    c = core()
    for _ in range(500):
        c.predict(0.02, np.full(N, 0.01))
        c.update(VX, [rng.normal()], np.array([[0.05]]))
        c.update(YAW, [rng.uniform(-3, 3)], np.array([[0.05]]))
    assert np.allclose(c.P, c.P.T)
    assert positive_definite(c.P)


def test_an_angle_innovation_takes_the_short_way_round():
    c = core()
    c.x[5] = 3.0
    info = c.update(YAW, [-3.0], np.array([[0.01]]))
    assert info.innovation == pytest.approx([2 * np.pi - 6.0])
    assert -np.pi <= c.x[5] < np.pi


def test_an_outlier_is_refused_and_the_state_is_kept():
    c = core(gate_probability=0.99)
    before = c.x.copy(), c.P.copy()
    info = c.update(VX, [100.0], np.array([[0.01]]))
    assert info.gated and info.gain is None
    assert np.array_equal(c.x, before[0]) and np.array_equal(c.P, before[1])
    assert not c.update(VX, [0.1], np.array([[0.01]])).gated


def test_the_threshold_is_the_chi_square_of_the_size():
    c = core(gate_probability=0.95)
    assert c.threshold(1) == pytest.approx(3.841, abs=1e-3)
    assert c.threshold(3) == pytest.approx(7.815, abs=1e-3)
    assert core().threshold(1) == np.inf


@pytest.mark.parametrize("value", [np.nan, np.inf])
def test_a_measurement_that_is_not_finite_is_refused(value):
    c = core()
    info = c.update(VX, [value], np.array([[0.01]]))
    assert info.gated
    assert np.all(np.isfinite(c.x)) and np.all(np.isfinite(c.P))


def test_a_noise_that_is_not_positive_definite_is_refused():
    c = EkfCore([0.0] * N, planar=False)
    info = c.update(VX, [1.0], np.array([[0.0]]))
    assert info.gated and c.skipped == 1


def test_two_d_mode_holds_the_height_roll_pitch_and_their_rates_at_zero():
    c = EkfCore(P0, planar=True)
    c.x[[2, 3, 4, 8, 9, 10]] = 1.0
    c.predict(0.1, np.full(N, 0.1))
    c.update(Source("vz", (8,)), [0.5], np.array([[0.01]]))
    assert np.all(c.x[[2, 3, 4, 8, 9, 10]] == 0.0)
    assert np.all(c.P[[2, 3, 4, 8, 9, 10], :] == 0.0)
    assert c.P[0, 0] > 0.0


def test_a_covariance_that_grows_beyond_all_use_starts_again():
    c = EkfCore(P0, planar=False, max_trace=1.0)
    for _ in range(100):
        c.predict(1.0, np.full(N, 1.0))
    assert c.resets >= 1
    assert np.trace(c.P) <= 1.0 + N


def test_a_state_that_is_not_finite_is_replaced():
    c = core()
    c.x[0] = np.nan
    c.predict(0.1, np.full(N, 0.01))
    assert np.all(np.isfinite(c.x))


def test_a_measurement_that_makes_s_almost_singular_is_refused_not_inverted():
    c = EkfCore([1e-30] * N, planar=False)
    before = c.x.copy()
    info = c.update(Source("vxy", (6, 7)), [1.0, 1.0], np.diag([1e-2, 1e-30]))
    assert info.gated and np.array_equal(c.x, before) and c.skipped == 1
    assert np.all(np.isfinite(c.P))
