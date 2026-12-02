"""The Sage-Husa laws against values worked out by hand, and the safeguards."""

import numpy as np
import pytest
from rover_aekf.ekf_core import EkfCore, Source, UpdateInfo, positive_definite
from rover_aekf.estimator import Estimator
from rover_aekf.model import N
from rover_aekf.sage_husa import Adaptation, SageHusa, condition, weight

pytestmark = pytest.mark.unit

VX = Source("vx", (6,))
LOOSE = Adaptation(
    warmup_updates=0, max_change_ratio=100.0, r_ratio_bound=1000.0, q_ratio_bound=1000.0
)


def info(innovation=0.2, prior=0.01, posterior=0.02, gain=0.5):
    p = np.zeros((N, N))
    p[6, 6] = prior
    post = np.zeros((N, N))
    post[6, 6] = posterior
    k = np.zeros((N, 1))
    k[6, 0] = gain
    return UpdateInfo(
        VX, np.array([innovation]), np.array([0.1]), np.eye(1), k, p, post, 0.0, False
    )


def test_the_weight_of_the_newest_evidence():
    assert weight(0.9, 0) == pytest.approx(1.0)
    assert weight(0.9, 1) == pytest.approx(0.1 / (1 - 0.81))
    assert weight(0.98, 10_000) == pytest.approx(0.02)


def test_the_forgetting_factor_must_be_between_0_and_1():
    for bad in (0.0, 1.0, 1.5, -0.1):
        with pytest.raises(ValueError, match="forgetting"):
            SageHusa(Adaptation(forgetting=bad))


def test_r_is_the_innovation_covariance_less_the_prediction_covariance():
    law = SageHusa(LOOSE)
    r = np.array([[0.01]])
    # first adaptation, d = 1: R = e^2 - H P- H^T = 0.04 - 0.01
    assert law.adapt_r(info(), r, r)[0, 0] == pytest.approx(0.03)
    # second, d = 0.1 / 0.19 with b = 0.9
    law = SageHusa(Adaptation(forgetting=0.9, warmup_updates=0, max_change_ratio=100.0))
    first = law.adapt_r(info(), r, r)
    d = 0.1 / (1 - 0.81)
    expected = (1 - d) * first[0, 0] + d * (0.04 - 0.01)
    assert law.adapt_r(info(), first, r)[0, 0] == pytest.approx(expected)


def test_q_is_the_gain_evidence_plus_what_the_posterior_gained_over_the_old_one():
    law = SageHusa(LOOSE)
    dt = 0.02
    q_step = np.full(N, 0.001)
    previous = np.zeros((N, N))
    previous[6, 6] = 0.015
    out = law.adapt_q(info(), np.eye(N), previous, q_step, dt, q_step)
    # K e e^T K^T = (0.5 * 0.2)^2 = 0.01, plus P+ - F P+prev F^T = 0.02 - 0.015
    assert out[6] == pytest.approx(0.015)
    assert out[0] == pytest.approx(0.001 / 100.0)  # nothing seen, down by the largest step


def test_a_raw_estimate_that_is_negative_is_held_at_the_floor():
    law = SageHusa(Adaptation(warmup_updates=0, max_change_ratio=1e9, r_floor=1e-4))
    r = np.array([[0.01]])
    # the innovation is smaller than the prediction covariance, so the raw estimate is negative
    out = law.adapt_r(info(innovation=0.01, prior=0.05), r, r)
    assert out[0, 0] == pytest.approx(1e-4)


def test_each_element_moves_by_at_most_the_ratio_per_update():
    law = SageHusa(Adaptation(warmup_updates=0, max_change_ratio=1.5))
    r = np.array([[0.01]])
    assert law.adapt_r(info(innovation=3.0), r, r)[0, 0] == pytest.approx(0.015)
    assert law.adapt_r(info(innovation=0.0), r, r)[0, 0] == pytest.approx(0.01 / 1.5)


def test_r_stays_within_the_bound_of_its_start():
    law = SageHusa(Adaptation(warmup_updates=0, max_change_ratio=1e9, r_ratio_bound=10.0))
    r = np.array([[0.01]])
    assert law.adapt_r(info(innovation=30.0), r, r)[0, 0] == pytest.approx(0.1)


def test_nothing_changes_during_the_warm_up_or_when_switched_off():
    law = SageHusa(Adaptation(warmup_updates=3, max_change_ratio=100.0))
    r = np.array([[0.01]])
    assert [law.adapt_r(info(), r, r)[0, 0] for _ in range(3)] == [0.01] * 3
    assert law.adapt_r(info(), r, r)[0, 0] != 0.01
    off = SageHusa(Adaptation(adapt_r=False, adapt_q=False, warmup_updates=0))
    assert off.adapt_r(info(), r, r)[0, 0] == 0.01
    q = np.full(N, 0.001)
    assert np.array_equal(off.adapt_q(info(), np.eye(N), np.zeros((N, N)), q, 0.02, q), q)


@pytest.mark.parametrize("dt", [0.0, -1.0, 2.0])
def test_q_is_frozen_without_a_sensible_step(dt):
    law = SageHusa(LOOSE)
    q = np.full(N, 0.001)
    assert np.array_equal(law.adapt_q(info(), np.eye(N), np.zeros((N, N)), q, dt, q), q)


def test_a_state_held_in_two_d_mode_keeps_zero_noise():
    law = SageHusa(LOOSE)
    q = np.full(N, 0.001)
    q[[2, 3]] = 0.0
    out = law.adapt_q(info(), np.eye(N), np.zeros((N, N)), q, 0.02, q)
    assert out[2] == 0.0 and out[3] == 0.0 and out[6] > 0.0


def test_an_estimate_that_is_not_finite_leaves_the_noise_as_it_was():
    law = SageHusa(LOOSE)
    r = np.array([[0.01]])
    assert law.adapt_r(info(innovation=np.nan), r, r)[0, 0] == 0.01


def test_condition_keeps_a_full_matrix_positive_definite():
    previous = np.diag([0.01, 0.01])
    wild = np.array([[0.02, 0.5], [0.5, 0.02]])  # indefinite
    out = condition(wild, previous, np.array([1e-4, 1e-4]), np.array([1.0, 1.0]), 100.0, False)
    assert positive_definite(out)
    assert np.allclose(out, out.T)


def test_r_and_q_stay_positive_definite_over_10000_hostile_steps():
    rng = np.random.default_rng(5)
    sources = {"vx": VX, "yaw": Source("yaw", (5,))}
    e = Estimator(sources, SageHusa(Adaptation(warmup_updates=5)), np.full(N, 0.05), [0.01] * N)
    t = 0.0
    for k in range(10_000):
        t += 0.02
        z = rng.normal(0, 50 if k % 97 == 0 else 1.0)  # an outlier now and then
        e.process("vx", [z], [0.01], t)
        e.process("yaw", [rng.uniform(-9, 9)], [0.01], t)
        if k % 500 == 0:
            e.process("vx", [np.nan], [0.01], t)
    for r in e.r.values():
        assert positive_definite(r)
    assert np.all(e.q_rate > 0.0) and np.all(np.isfinite(e.q_rate))
    assert positive_definite(e.core.P + 1e-12 * np.eye(N))


def run_velocity_case(adaptation, steps=4000):
    """A velocity of 1 m/s measured with noise of 0.2 m/s, told it is 0.02 (as in the paper)."""
    rng = np.random.default_rng(11)
    e = Estimator({"vx": VX}, SageHusa(adaptation), np.full(N, 0.001), [0.01] * N, planar=False)
    t = 0.0
    for _ in range(steps):
        t += 0.02
        e.process("vx", [1.0 + rng.normal(0, 0.2)], [0.0004], t)
    return e


def test_a_noise_ten_times_too_small_is_found_again():
    e = run_velocity_case(Adaptation(warmup_updates=10, max_change_ratio=1.2, adapt_q=False))
    assert e.r["vx"][0, 0] == pytest.approx(0.04, rel=0.3)
    assert e.core.x[6] == pytest.approx(1.0, abs=0.1)


def test_adapting_both_does_not_let_q_run_away_from_r():
    e = run_velocity_case(Adaptation(warmup_updates=10, max_change_ratio=1.2))
    assert e.q_rate[6] <= 10.0 * 0.001 * (1 + 1e-9)
    assert e.r["vx"][0, 0] >= 0.0004 / 100.0
    assert e.core.x[6] == pytest.approx(1.0, abs=0.3)


def test_a_direct_core_check_with_the_update_info_of_a_real_step():
    c = EkfCore([0.01] * N, planar=False)
    c.predict(0.02, np.full(N, 0.001))
    real = c.update(VX, [0.3], np.array([[0.01]]))
    law = SageHusa(LOOSE)
    q = np.full(N, 0.001)
    out = law.adapt_q(real, c.last_f, c.previous_posterior, q, 0.02, q)
    assert np.all(out > 0.0) and out.shape == (N,)
