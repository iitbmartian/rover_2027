"""The estimator: time order, the noise of a sensor, what it refuses and what it reports."""

import numpy as np
import pytest
from rover_ukf_custom.estimator import Estimator, build_sources, named_states
from rover_ukf_custom.model import N

pytestmark = pytest.mark.unit

WHEEL = (["vx", "vy", "vz"], 0.01)
YAW = (["vyaw"], 0.01)


def estimator(**kwargs):
    sources = build_sources(WHEEL, YAW, imu=(["roll", "pitch"], 0.1))
    return Estimator(sources, np.full(N, 0.001), [0.01] * N, **kwargs)


def test_the_sources_are_four_wheels_the_body_yaw_and_what_is_switched_on():
    assert len(build_sources(WHEEL, YAW)) == 5
    imu = build_sources(WHEEL, YAW, imu=(["roll", "pitch", "vroll", "vyaw"], 0.1))
    assert imu["imu_orientation"].states == (3, 4) and imu["imu_rates"].states == (9, 11)
    assert "gps" in build_sources(WHEEL, YAW, gps=(["x", "y"], 1.0))
    with pytest.raises(ValueError, match="unknown states"):
        named_states(["yawn"], "imu")


def test_a_velocity_moves_the_pose_and_asking_ahead_does_not_move_the_estimate():
    e = estimator()
    for k in range(1, 201):
        for w in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
            e.process(w, [1.0, 0.0, 0.0], [0.01] * 3, 0.02 * k)
    x, _ = e.state_at(4.0)
    ahead, _ = e.state_at(5.0)
    assert x[6] == pytest.approx(1.0, abs=0.05) and x[0] == pytest.approx(4.0, abs=0.2)
    assert ahead[0] == pytest.approx(x[0] + 1.0, abs=0.1)
    assert e.state_at(4.0)[0][0] == pytest.approx(x[0])


def test_each_message_brings_its_variance_and_a_bad_one_is_replaced():
    sure, unsure, bad = estimator(), estimator(), estimator()
    sure.process("body_yaw", [1.0], [0.0001], 1.0)
    unsure.process("body_yaw", [1.0], [1.0], 1.0)
    bad.process("body_yaw", [1.0], [np.nan], 1.0)
    assert sure.core.x[11] > 0.9 > 0.1 > unsure.core.x[11]
    assert bad.core.x[11] == pytest.approx(0.5)  # the default 0.01 against P0 0.01


def test_data_older_than_the_state_or_not_finite_is_not_used():
    e = estimator()
    assert not e.process("body_yaw", [np.nan], [0.01], 1.0)
    assert not e.process("body_yaw", [0.1], [0.01], np.inf)
    assert e.time is None
    assert e.process("body_yaw", [0.1], [0.01], 2.0)
    assert not e.process("body_yaw", [0.1], [0.01], 1.9)
    assert e.report()["out_of_order"] == 1


def test_an_outlier_is_gated_and_counted_per_sensor():
    e = estimator(gate_probability=0.999)
    for k in range(1, 50):
        e.process("body_yaw", [0.1], [0.01], 0.02 * k)
    assert not e.process("body_yaw", [50.0], [0.01], 1.5)
    report = e.report()
    assert report["body_yaw.gated"] == 1 and report["body_yaw.updates"] == 49


@pytest.mark.parametrize("q", [[0.1] * 11, [0.1] * 11 + [-1.0], [0.1] * 11 + [np.nan]])
def test_a_process_noise_that_is_not_usable_is_refused(q):
    with pytest.raises(ValueError, match="process noise"):
        Estimator(build_sources(WHEEL, YAW), q, [0.01] * N)
