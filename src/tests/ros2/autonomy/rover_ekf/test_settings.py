"""config/localization.yaml: what each switch changes, and that a wrong entry is refused."""

import copy
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_ekf.settings import (
    ekf_parameters,
    load_settings,
    navsat_parameters,
    node_parameters,
    switches,
)

pytestmark = pytest.mark.unit

FILE = Path(get_package_share_directory("rover_ekf")) / "config" / "localization.yaml"
IMU_FLAGS = [False] * 3 + [True, True, False] + [False] * 3 + [True] * 3 + [False] * 3
WHEEL_FLAGS = [False] * 6 + [True] * 3 + [False] * 6


@pytest.fixture
def settings():
    return load_settings(FILE)


def given(**kwargs):
    return {k: str(v) for k, v in kwargs.items()}


def test_the_file_as_shipped_fuses_the_wheels_only(settings):
    on = switches(settings)
    assert on == {
        "use_imu": False,
        "use_gps": False,
        "publish_tf": True,
        "noisy_wheels": False,
        "high_rate": False,
        "use_sim_time": False,
    }
    params = ekf_parameters(settings, on)
    assert params["two_d_mode"] is True
    assert params["frequency"] == 50.0
    assert params["odom0"] == "wheel_fl/odom_relayed" and params["odom3"] == "wheel_rr/odom_relayed"
    assert [params[f"odom{i}_config"] for i in range(4)] == [WHEEL_FLAGS] * 4
    assert params["odom4"] == "wheel_odom/body"
    assert [i for i, v in enumerate(params["odom4_config"]) if v] == [11]  # vyaw only
    assert "imu0" not in params and "odom5" not in params


def test_a_launch_argument_wins_over_the_file_and_an_empty_one_does_not(settings):
    on = switches(settings, given(use_imu="True", use_gps="1", publish_tf="", use_sim_time="false"))
    assert (on["use_imu"], on["use_gps"], on["publish_tf"], on["use_sim_time"]) == (
        True,
        True,
        True,
        False,
    )
    with pytest.raises(ValueError, match="true or false"):
        switches(settings, given(use_imu="maybe"))
    with pytest.raises(ValueError, match="unknown switch"):
        switches(settings, given(use_radar="true"))


def test_the_imu_adds_roll_pitch_and_the_rates_and_turns_the_filter_3d(settings):
    params = ekf_parameters(settings, switches(settings, given(use_imu=True)))
    assert params["imu0"] == "imu_relay"
    assert params["imu0_config"] == IMU_FLAGS
    assert params["imu0_relative"] is False
    assert params["two_d_mode"] is False


def test_gps_adds_x_and_y(settings):
    params = ekf_parameters(settings, switches(settings, given(use_gps=True)))
    assert params["odom5"] == "odometry/gps"
    assert [i for i, v in enumerate(params["odom5_config"]) if v] == [0, 1]
    assert params["two_d_mode"] is True


def test_the_matrices_are_the_15_values_on_the_diagonal(settings):
    params = ekf_parameters(settings, switches(settings))
    q, p = params["process_noise_covariance"], params["initial_estimate_covariance"]
    assert len(q) == len(p) == 225
    assert q[::16] == settings["ekf"]["process_noise_diagonal"]
    assert p[::16] == settings["ekf"]["initial_estimate_diagonal"]
    assert sum(1 for v in q if v) == sum(1 for v in p if v) == 15


def test_publish_tf_and_the_clock_follow_the_switches(settings):
    params = ekf_parameters(
        settings, switches(settings, given(publish_tf=False, use_sim_time=True))
    )
    assert params["publish_tf"] is False
    assert params["use_sim_time"] is True


def test_high_rate_uses_every_sample(settings):
    on = switches(settings, given(high_rate=True, use_imu=True))
    params = ekf_parameters(settings, on)
    assert params["frequency"] == 100.0
    assert [params[k] for k in ("odom0_queue_size", "odom4_queue_size", "imu0_queue_size")] == [
        100
    ] * 3
    assert node_parameters(settings, on)["steer_wheel_splitter"]["min_dt"] == 0.0
    assert node_parameters(settings, switches(settings))["steer_wheel_splitter"]["min_dt"] == 0.01


def test_noise_reaches_the_wheels_only_when_asked_and_per_wheel_wins(settings):
    quiet = node_parameters(settings, switches(settings))
    assert all("noise_stddev" not in quiet[w] for w in ("wheel_fl", "wheel_rr"))
    settings["wheels"]["per_wheel"] = {
        "wheel_fr": {"steer_noise_stddev": 0.05, "noise_stddev": 1.0}
    }
    noisy = node_parameters(settings, switches(settings, given(noisy_wheels=True)))
    assert noisy["wheel_fl"]["noise_stddev"] == 3.3367
    assert noisy["wheel_fr"]["noise_stddev"] == 1.0
    assert noisy["wheel_fr"]["steer_noise_stddev"] == 0.05
    assert [
        noisy[w]["wheel"] for w in noisy if w.startswith("wheel_f") or w.startswith("wheel_r")
    ] == [
        "wheel_fl",
        "wheel_fr",
        "wheel_rl",
        "wheel_rr",
    ]
    assert "noise" not in noisy["wheel_fl"] and "per_wheel" not in noisy["wheel_fl"]


def test_navsat_takes_its_imu_topic_apart_from_the_parameters(settings):
    params, imu_topic = navsat_parameters(settings, switches(settings, given(use_sim_time=True)))
    assert imu_topic == "imu_relay"
    assert "imu_topic" not in params
    assert params["use_sim_time"] is True and params["use_odometry_yaw"] is False


@pytest.mark.parametrize(
    "edit,message",
    [
        (lambda s: s["ekf"].update(process_noise_diagonal=[0.1] * 14), "needs 15 values"),
        (lambda s: s["ekf"].update(initial_estimate_diagonal=[-1.0] * 15), "not negative"),
        (lambda s: s["sources"]["imu"].update(fuse=["roll", "yawn"]), "unknown states"),
        (lambda s: s["wheels"]["per_wheel"].update(wheel_xx={}), "unknown wheels"),
        (lambda s: s["switches"].update(use_imu="sometimes"), "true or false"),
    ],
)
def test_a_wrong_entry_is_refused_by_name(settings, edit, message):
    edit(settings)
    with pytest.raises(ValueError, match=message):
        on = switches(settings, given(use_imu=True))
        ekf_parameters(settings, on)
        node_parameters(settings, on)


def test_a_file_without_a_section_or_a_switch_is_refused(tmp_path):
    text = yaml.safe_load(FILE.read_text())
    for name, change in (
        ("no_wheels", lambda d: d.pop("wheels")),
        ("no_switch", lambda d: d["switches"].pop("use_imu")),
    ):
        data = copy.deepcopy(text)
        change(data)
        path = tmp_path / f"{name}.yaml"
        path.write_text(yaml.safe_dump(data))
        with pytest.raises(ValueError, match="lacks"):
            load_settings(path)
    with pytest.raises(ValueError, match="cannot read"):
        load_settings(tmp_path / "missing.yaml")
