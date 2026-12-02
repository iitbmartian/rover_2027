"""The laws of arXiv 1702.00884 against values worked out by hand, and their guards."""

import numpy as np
import pytest
from rover_aekf_paper.ekf_core import Source, UpdateInfo, positive_definite
from rover_aekf_paper.estimator import Estimator
from rover_aekf_paper.model import N
from rover_aekf_paper.paper_law import Adaptation, PaperLaw

pytestmark = pytest.mark.unit

VX = Source("vx", (6,))


def info(innovation=0.2, residual=0.1, prior=0.01, gain=0.5):
    p = np.zeros((N, N))
    p[6, 6] = prior
    k = np.zeros((N, 1))
    k[6, 0] = gain
    return UpdateInfo(
        VX, np.array([innovation]), np.array([residual]), np.eye(1), k, p, p, 0.0, False
    )


def test_alpha_must_be_from_0_to_below_1():
    for bad in (1.0, 1.5, -0.1):
        with pytest.raises(ValueError, match="alpha"):
            PaperLaw(Adaptation(alpha=bad))
    PaperLaw(Adaptation(alpha=0.0))


def test_r_is_alpha_r_plus_the_rest_of_the_residual_and_the_prior():
    # Eq. 11: 0.3 * 0.04 + 0.7 * (0.1^2 + 0.01) = 0.012 + 0.014
    out = PaperLaw().adapt_r(info(), np.array([[0.04]]), np.array([[0.04]]))
    assert out[0, 0] == pytest.approx(0.026)


def test_q_is_alpha_q_plus_the_part_of_the_innovation_the_gain_passes_on():
    # Eq. 15: 0.3 * 0.001 + 0.7 * (0.5 * 0.2)^2 = 0.0003 + 0.007
    q = np.zeros(N)
    q[6] = 0.001
    out = PaperLaw(Adaptation(q_min_ratio=0.0)).adapt_q(
        info(), np.eye(N), np.zeros((N, N)), q, 1.0, q
    )
    assert out[6] == pytest.approx(0.0073)
    assert np.count_nonzero(out) == 1  # a state held at zero stays zero


def test_nothing_is_subtracted_so_r_and_q_stay_positive_for_any_input():
    law = PaperLaw(Adaptation(q_min_ratio=0.0))
    rng = np.random.default_rng(3)
    r, q = np.array([[0.04]]), np.full(N, 0.01)
    for _ in range(2000):
        i = info(rng.normal(0, 3), rng.normal(0, 3), abs(rng.normal(0, 0.1)), rng.uniform(0, 1))
        r = law.adapt_r(i, r, r)
        q = law.adapt_q(i, np.eye(N), np.zeros((N, N)), q, 0.02, q)
        assert r[0, 0] > 0.0 and np.all(q >= 0.0)


def test_a_q_that_no_measurement_touches_decays_without_a_floor_and_holds_with_one():
    q0 = np.full(N, 0.01)
    for ratio, held in ((0.0, False), (0.1, True)):
        law, q = PaperLaw(Adaptation(q_min_ratio=ratio)), q0.copy()
        for _ in range(200):
            q = law.adapt_q(info(), np.eye(N), np.zeros((N, N)), q, 1.0, q0)
        assert (q[0] >= 0.001 - 1e-12) == held
        assert (q[0] < 1e-12) == (not held)


def test_a_value_that_is_not_finite_changes_nothing():
    law = PaperLaw()
    r = np.array([[0.04]])
    assert np.array_equal(law.adapt_r(info(residual=np.nan), r, r), r)
    q = np.full(N, 0.01)
    assert np.array_equal(
        law.adapt_q(info(innovation=np.nan), np.eye(N), np.zeros((N, N)), q, 0.02, q), q
    )


def test_a_gap_in_the_data_a_gated_update_and_a_switch_off_leave_the_noise_alone():
    r, q = np.array([[0.04]]), np.full(N, 0.01)
    on = PaperLaw()
    assert np.array_equal(on.adapt_q(info(), np.eye(N), np.zeros((N, N)), q, 5.0, q), q)
    assert np.array_equal(on.adapt_q(info(), np.eye(N), np.zeros((N, N)), q, 0.0, q), q)
    gated = UpdateInfo(VX, np.array([9.0]), None, np.eye(1), None, np.eye(N), np.eye(N), 99.0, True)
    assert np.array_equal(on.adapt_r(gated, r, r), r)
    off = PaperLaw(Adaptation(adapt_r=False, adapt_q=False))
    assert np.array_equal(off.adapt_r(info(), r, r), r)
    assert np.array_equal(off.adapt_q(info(), np.eye(N), np.zeros((N, N)), q, 0.02, q), q)


def test_full_matrices_stay_positive_definite_when_diagonal_only_is_off():
    law = PaperLaw(Adaptation(diagonal_only=False, r_min_ratio=1e-3))
    source = Source("v2", (6, 7))
    p = np.eye(N) * 0.01
    k = np.zeros((N, 2))
    k[6, 0] = k[7, 1] = 0.5
    i = UpdateInfo(
        source, np.array([0.3, -0.3]), np.array([0.2, 0.1]), np.eye(2), k, p, p, 0.0, False
    )
    r = np.eye(2) * 0.04
    for _ in range(50):
        r = law.adapt_r(i, r, r)
    assert positive_definite(r) and abs(r[0, 1]) > 0.0


def run_velocity_case(steps=4000):
    """A velocity of 1 m/s measured with noise of 0.2 m/s, told it is 0.02 (as in the paper)."""
    rng = np.random.default_rng(11)
    e = Estimator({"vx": VX}, PaperLaw(), np.full(N, 0.001), [0.01] * N, planar=False)
    t = 0.0
    for _ in range(steps):
        t += 0.02
        e.process("vx", [1.0 + rng.normal(0, 0.2)], [0.0004], t)
    return e


def test_a_noise_ten_times_too_small_is_found_again():
    e = run_velocity_case()
    assert e.core.x[6] == pytest.approx(1.0, abs=0.1)
    assert np.isfinite(e.r["vx"][0, 0]) and e.r["vx"][0, 0] > 0.0004
    assert np.all(np.isfinite(e.q_rate))


def test_a_sensor_that_always_reads_zero_cannot_drive_r_to_zero():
    """The residual of such a sensor is 0, without a floor R falls until S is singular."""
    zero = info(innovation=0.0, residual=0.0, prior=0.0)
    r0 = np.array([[0.01]])
    r = r0.copy()
    for _ in range(500):
        r = PaperLaw().adapt_r(zero, r, r0)
    assert r[0, 0] == pytest.approx(1e-4)
    r = r0.copy()
    for _ in range(500):
        r = PaperLaw(Adaptation(r_min_ratio=0.0)).adapt_r(zero, r, r0)
    assert r[0, 0] < 1e-100  # the paper's law as written
