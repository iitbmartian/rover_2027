"""The grid filter: where a known peak goes, that mass is kept, what a correction does."""

import numpy as np
import pytest
from rover_histogram_filter.grid import GridSettings, HistogramFilter, shift_cells, wrap

pytestmark = pytest.mark.unit


def sharp(**kwargs):
    base = {"position_noise": 0.0, "yaw_noise": 0.0, "start_position_sigma": 0.01}
    return HistogramFilter(GridSettings(**(base | kwargs)))


def test_a_cell_shift_moves_content_and_drops_what_leaves():
    a = np.arange(16.0).reshape(1, 4, 4)
    moved = shift_cells(a, 1, -1)
    assert moved[0, 1, 0] == a[0, 0, 1] and moved[0, 0].sum() == 0 and moved[0, :, 3].sum() == 0
    assert shift_cells(a, 9, 0).sum() == 0


def test_the_belief_starts_as_a_peak_at_the_start_pose():
    f = HistogramFilter(x=1.0, y=-2.0, yaw=0.5)
    x, y, yaw, _ = f.mean()
    assert (x, y, yaw) == pytest.approx((1.0, -2.0, 0.5), abs=0.05)
    assert f.belief.sum() == pytest.approx(1.0)


def test_a_steady_velocity_moves_the_peak_that_far():
    f = sharp()
    for _ in range(400):
        f.predict(0.5, 0.0, 0.0, 0.05)  # 10 m
    x, y, yaw, _ = f.mean()
    assert x == pytest.approx(10.0, abs=0.1) and y == pytest.approx(0.0, abs=0.1)
    assert f.mass_lost < 1e-6  # the window followed


def test_a_move_smaller_than_a_cell_is_not_lost_nor_blurred():
    f = sharp()
    for _ in range(1000):
        f.predict(0.1, 0.0, 0.0, 0.01)  # 1 mm per step, 100 times below a cell
    x, _, _, _ = f.mean()
    assert x == pytest.approx(1.0, abs=0.06)
    assert np.sqrt(f.covariance()[0, 0]) < 0.06  # no spread from interpolation


def test_the_velocity_is_in_the_body_frame_and_follows_the_yaw():
    f = sharp(start_yaw_sigma=0.01)
    f2 = HistogramFilter(GridSettings(position_noise=0.0, yaw_noise=0.0), yaw=np.pi / 2)
    for _ in range(100):
        f.predict(0.0, 1.0, 0.0, 0.02)  # left of the rover, facing +x
        f2.predict(1.0, 0.0, 0.0, 0.02)  # ahead, facing +y
    assert f.mean()[:2] == pytest.approx((0.0, 2.0), abs=0.1)
    assert f2.mean()[:2] == pytest.approx((0.0, 2.0), abs=0.1)


def test_a_turn_changes_the_yaw_and_wraps_around():
    f = sharp()
    for _ in range(200):
        f.predict(0.0, 0.0, 0.5, 0.05)  # 5 rad
    assert float(wrap(f.mean()[2] - 5.0)) == pytest.approx(0.0, abs=0.1)


def test_with_no_correction_the_spread_only_grows_and_the_mass_is_kept():
    f = HistogramFilter(GridSettings(position_noise=0.1))
    spread = []
    for k in range(300):
        f.predict(0.2, 0.0, 0.0, 0.05, var_velocity=0.01)
        if k % 100 == 99:
            spread.append(np.sqrt(f.covariance()[1, 1]))
    assert spread[0] < spread[1] < spread[2]
    assert f.belief.sum() == pytest.approx(1.0)
    assert f.corrections == 0


def test_a_position_fix_pulls_the_mean_and_narrows_the_spread():
    f = HistogramFilter(GridSettings(position_noise=0.2))
    for _ in range(200):
        f.predict(0.0, 0.0, 0.0, 0.05)
    before = f.covariance()[0, 0]
    assert f.correct_position(0.4, -0.3, 0.01, 0.01)
    x, y, _, _ = f.mean()
    assert (x, y) == pytest.approx((0.4, -0.3), abs=0.1)
    assert f.covariance()[0, 0] < before


def test_the_weight_of_a_fix_goes_with_its_variance():
    loose = HistogramFilter(GridSettings(position_noise=0.3))
    tight = HistogramFilter(GridSettings(position_noise=0.3))
    for f in (loose, tight):
        for _ in range(200):
            f.predict(0.0, 0.0, 0.0, 0.05)
    loose.correct_position(1.0, 0.0, 4.0, 4.0)
    tight.correct_position(1.0, 0.0, 0.01, 0.01)
    assert tight.mean()[0] > loose.mean()[0] > 0.0


def test_an_absolute_yaw_corrects_the_yaw_only():
    f = HistogramFilter(GridSettings(yaw_noise=0.3))
    for _ in range(100):
        f.predict(0.0, 0.0, 0.0, 0.05)
    x0, y0, _, _ = f.mean()
    assert f.correct_yaw(0.6, 0.01)
    x, y, yaw, _ = f.mean()
    assert yaw == pytest.approx(0.6, abs=0.1) and (x, y) == pytest.approx((x0, y0), abs=1e-6)


def test_an_outlier_fix_does_not_remove_the_belief_and_bad_input_is_refused():
    f = HistogramFilter()
    assert f.correct_position(50.0, 50.0, 0.01, 0.01)  # a long way outside the window
    assert f.belief.sum() == pytest.approx(1.0) and f.resets == 0
    before = f.belief.copy()
    for bad in ((np.nan, 0.0, 1.0, 1.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 1.0, -1.0)):
        assert not f.correct_position(*bad)
    assert not f.correct_yaw(np.nan, 1.0)
    assert np.array_equal(f.belief, before)


def test_a_belief_that_is_not_finite_starts_again_around_the_last_place():
    f = HistogramFilter(x=3.0, y=1.0)
    f.belief[:] = np.nan
    f.predict(0.0, 0.0, 0.0, 0.05)
    assert f.resets == 1 and f.belief.sum() == pytest.approx(1.0)
    assert np.isfinite(f.covariance()).all()


def test_bad_steps_and_velocities_are_skipped_and_counted():
    f = HistogramFilter()
    before = f.belief.copy()
    for dt, v in ((0.0, 1.0), (-1.0, 1.0), (np.nan, 1.0), (0.05, np.nan), (0.05, np.inf)):
        assert not f.predict(v, 0.0, 0.0, dt)
    assert f.skipped == 5 and np.array_equal(f.belief, before)


def test_the_window_follows_the_rover_far_beyond_its_size():
    f = sharp(half_size=2.0)
    for _ in range(1000):
        f.predict(1.0, 0.0, 0.0, 0.05)  # 50 m through a 4 m window
    assert f.mean()[0] == pytest.approx(50.0, abs=0.2)
    assert f.belief.sum() == pytest.approx(1.0) and f.resets == 0
    assert f.mass_lost > 0.0  # the part of the yaw spread that leaves the narrow window is counted


def test_the_covariance_is_symmetric_and_positive():
    f = HistogramFilter(GridSettings(position_noise=0.2, yaw_noise=0.1))
    for _ in range(100):
        f.predict(0.3, 0.1, 0.2, 0.05)
    c = f.covariance()
    assert np.allclose(c, c.T) and np.linalg.eigvalsh(c)[0] > -1e-12


@pytest.mark.parametrize(
    "kwargs",
    [{"resolution": 0.0}, {"half_size": 0.2}, {"yaw_bins": 3}],
)
def test_a_grid_that_cannot_work_is_refused(kwargs):
    with pytest.raises(ValueError, match="the grid needs"):
        HistogramFilter(GridSettings(**kwargs))
