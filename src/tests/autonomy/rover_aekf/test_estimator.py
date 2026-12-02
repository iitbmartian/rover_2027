"""The estimator: time order, first noise of a sensor, what it refuses and what it reports."""

import numpy as np
import pytest
from rover_aekf.estimator import Estimator, build_sources, named_states
from rover_aekf.model import N
from rover_aekf.sage_husa import Adaptation, SageHusa

pytestmark = pytest.mark.unit

OFF = SageHusa(Adaptation(adapt_r=False, adapt_q=False))
WHEEL = (["vx", "vy", "vz"], 0.01)
YAW = (["vyaw"], 0.01)


def estimator(law=OFF, **kwargs):
    sources = build_sources(WHEEL, YAW, imu=(["roll", "pitch"], 0.1))
    return Estimator(sources, law, np.full(N, 0.01), [0.01] * N, **kwargs)


def test_the_sources_are_four_wheels_the_body_yaw_and_what_is_switched_on():
    assert sorted(build_sources(WHEEL, YAW)) == [
        "body_yaw",
        "wheel_fl",
        "wheel_fr",
        "wheel_rl",
        "wheel_rr",
    ]
    imu = build_sources(WHEEL, YAW, imu=(["roll", "pitch", "vroll", "vyaw"], 0.1))
    assert imu["imu_orientation"].states == (3, 4) and imu["imu_rates"].states == (9, 11)
    assert "imu_rates" not in build_sources(WHEEL, YAW, imu=(["roll"], 0.1))
    assert "gps" in build_sources(WHEEL, YAW, gps=(["x", "y"], 1.0))
    assert named_states(["vyaw", "x"], "t") == (11, 0)
    with pytest.raises(ValueError, match="unknown states"):
        named_states(["yawn"], "imu")


def test_a_velocity_moves_the_pose_and_a_later_state_is_predicted_not_stored():
    e = estimator(planar=True)
    for k in range(1, 201):
        for w in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
            e.process(w, [1.0, 0.0, 0.0], [0.01] * 3, 0.02 * k)
    x, _ = e.state_at(4.0)
    ahead, _ = e.state_at(5.0)
    assert x[6] == pytest.approx(1.0, abs=0.05)
    assert ahead[0] == pytest.approx(x[0] + 1.0, abs=0.1)
    assert e.state_at(4.0)[0][0] == pytest.approx(x[0])  # asking did not move the estimate


def test_the_first_variance_of_a_sensor_is_its_noise_and_a_bad_one_is_replaced():
    e = estimator()
    e.process("wheel_fl", [0.0, 0.0, 0.0], [0.04, np.nan, -1.0], 1.0)
    assert np.diag(e.r["wheel_fl"]) == pytest.approx([0.04, 0.01, 0.01])
    e.process("wheel_fl", [0.0, 0.0, 0.0], [9.0, 9.0, 9.0], 1.02)
    assert np.diag(e.r["wheel_fl"]) == pytest.approx([0.04, 0.01, 0.01])  # only the first is read


def test_data_older_than_the_state_is_dropped_and_counted():
    e = estimator()
    assert e.process("body_yaw", [0.1], [0.01], 2.0)
    assert not e.process("body_yaw", [0.1], [0.01], 1.9)
    assert e.report()["out_of_order"] == 1
    assert e.process("body_yaw", [0.1], [0.01], 2.0)  # the same time is fine


@pytest.mark.parametrize("bad", [np.nan, np.inf])
def test_a_value_or_a_time_that_is_not_finite_is_not_used(bad):
    e = estimator()
    assert not e.process("body_yaw", [bad], [0.01], 1.0)
    assert not e.process("body_yaw", [0.1], [0.01], bad)
    assert e.time is None


def test_an_outlier_is_gated_and_counted_per_sensor():
    e = estimator(gate_probability=0.999)
    for k in range(1, 50):
        e.process("body_yaw", [0.1], [0.01], 0.02 * k)
    assert not e.process("body_yaw", [50.0], [0.01], 1.5)
    report = e.report()
    assert report["body_yaw.gated"] == 1 and report["body_yaw.updates"] == 49
    assert report["wheel_fl.updates"] == 0


def test_the_report_has_the_noise_of_every_sensor_that_has_spoken():
    e = estimator()
    e.process("body_yaw", [0.1], [0.02], 1.0)
    report = e.report()
    assert report["body_yaw.r"] == pytest.approx([0.02])
    assert "wheel_fl.r" not in report
    assert len(report["q_rate"]) == N


def test_a_process_noise_that_is_not_usable_is_refused():
    sources = build_sources(WHEEL, YAW)
    for bad in ([0.1] * 11, [0.1] * 11 + [-1.0], [0.1] * 11 + [np.nan]):
        with pytest.raises(ValueError, match="process noise"):
            Estimator(sources, OFF, bad, [0.01] * N)


def test_the_adaptation_changes_the_noise_the_prediction_uses():
    law = SageHusa(Adaptation(warmup_updates=0, max_change_ratio=2.0, q_ratio_bound=100.0))
    e = estimator(law)
    q_before = e.q_rate.copy()
    rng = np.random.default_rng(0)
    for k in range(1, 300):
        e.process("body_yaw", [rng.normal(0, 1.0)], [0.01], 0.02 * k)
    assert not np.allclose(e.q_rate, q_before)
    assert e.r["body_yaw"][0, 0] > 0.01
