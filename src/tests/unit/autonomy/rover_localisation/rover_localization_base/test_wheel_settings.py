"""config/localization_base.yaml: what each switch changes, and that a wrong entry is refused."""

import copy
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_localization_base.rl_launch import flag
from rover_localization_base.wheel_settings import (
    gps_relay_parameters,
    load_wheel_settings,
    node_parameters,
    wheel_switches,
)

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("rover_localization_base"))
FILE = SHARE / "config" / "localization_base.yaml"


@pytest.mark.parametrize(
    "value,default,wanted",
    [("", True, True), ("False", True, False), ("0", True, False), ("1", False, True)],
)
def test_a_flag_of_a_launch_file_takes_true_false_and_empty(value, default, wanted):
    assert flag("gps_conversion", value, default) is wanted


def test_a_flag_that_is_neither_is_refused_by_name():
    with pytest.raises(ValueError, match="gps_conversion"):
        flag("gps_conversion", "maybe", True)


WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")


@pytest.fixture
def settings():
    return load_wheel_settings(FILE)


def given(**kwargs):
    return {k: str(v) for k, v in kwargs.items()}


def test_the_file_as_shipped_has_no_noise_and_the_normal_rate(settings):
    on = wheel_switches(settings)
    assert on == {
        "noisy_wheels": False,
        "high_rate": False,
        "use_sim_time": False,
        "wheel_input": "individual_wheels",
    }
    nodes = node_parameters(settings, on)
    assert sorted(nodes) == sorted(["covariance_relay", "steer_wheel_splitter", *WHEELS])
    assert nodes["steer_wheel_splitter"]["min_dt"] == 0.01
    assert [nodes[w]["wheel"] for w in WHEELS] == list(WHEELS)
    assert all("noise_stddev" not in nodes[w] for w in WHEELS)


def test_a_launch_argument_wins_over_the_file_and_an_empty_one_does_not(settings):
    on = wheel_switches(settings, given(noisy_wheels="True", high_rate="", use_sim_time="1"))
    assert on == {
        "noisy_wheels": True,
        "high_rate": False,
        "use_sim_time": True,
        "wheel_input": "individual_wheels",
    }
    with pytest.raises(ValueError, match="true or false"):
        wheel_switches(settings, given(noisy_wheels="maybe"))
    with pytest.raises(ValueError, match="unknown switch"):
        wheel_switches(settings, given(use_radar="true"))


def test_high_rate_passes_every_wheel_sample(settings):
    on = wheel_switches(settings, given(high_rate=True))
    assert node_parameters(settings, on)["steer_wheel_splitter"]["min_dt"] == 0.0


def test_noise_reaches_the_wheels_only_when_asked_and_per_wheel_wins(settings):
    settings["wheels"]["per_wheel"] = {
        "wheel_fr": {"steer_noise_stddev": 0.05, "noise_stddev": 1.0}
    }
    noisy = node_parameters(settings, wheel_switches(settings, given(noisy_wheels=True)))
    assert noisy["wheel_fl"]["noise_stddev"] == 3.3367
    assert noisy["wheel_fr"]["noise_stddev"] == 1.0
    assert noisy["wheel_fr"]["steer_noise_stddev"] == 0.05
    assert "noise" not in noisy["wheel_fl"] and "per_wheel" not in noisy["wheel_fl"]


def test_a_wrong_entry_is_refused_by_name(settings):
    settings["wheels"]["per_wheel"].update(wheel_xx={})
    with pytest.raises(ValueError, match="unknown wheels"):
        node_parameters(settings, wheel_switches(settings))
    settings["switches"]["noisy_wheels"] = "sometimes"
    with pytest.raises(ValueError, match="true or false"):
        wheel_switches(settings)


def test_a_file_without_a_section_or_a_switch_is_refused(tmp_path):
    text = yaml.safe_load(FILE.read_text())
    for name, change in (
        ("no_wheels", lambda d: d.pop("wheels")),
        ("no_switch", lambda d: d["switches"].pop("noisy_wheels")),
    ):
        data = copy.deepcopy(text)
        change(data)
        path = tmp_path / f"{name}.yaml"
        path.write_text(yaml.safe_dump(data))
        with pytest.raises(ValueError, match="lacks"):
            load_wheel_settings(path)
    with pytest.raises(ValueError, match="cannot read"):
        load_wheel_settings(tmp_path / "missing.yaml")


def test_the_frames_and_the_imu_variances_reach_the_chain_from_one_place(settings):
    settings["frames"] = {"odom": "map", "base": "rover"}
    settings["imu"]["gyro_noise_stddev"] = 0.3
    nodes = node_parameters(settings, wheel_switches(settings))
    assert nodes["wheel_fl"]["odom_frame"] == "map"
    assert nodes["steer_wheel_splitter"]["frame_id"] == "rover"
    assert nodes["covariance_relay"]["angular_velocity_variance"] == pytest.approx([0.1] * 3)


def test_the_gps_relay_gets_floor_plus_noise_squared(settings):
    settings["gps"] |= {"horizontal_stddev": 0.5, "vertical_stddev": 1.0, "variance_floor": 0.01}
    params = gps_relay_parameters(settings)
    assert (params["horizontal_variance"], params["vertical_variance"]) == (0.26, 1.01)
    assert params["origin_fixes"] == 25


def test_with_wheel_odometry_only_the_imu_relay_is_left(settings):
    on = wheel_switches(settings, given(wheel_input="wheel_odometry"))
    assert on["wheel_input"] == "wheel_odometry"
    assert list(node_parameters(settings, on)) == ["covariance_relay"]


def test_a_wheel_input_that_is_not_one_of_the_two_is_refused(settings):
    with pytest.raises(ValueError, match="wheel_input"):
        wheel_switches(settings, given(wheel_input="body"))


def test_wheel_odometry_with_noisy_wheels_adds_the_node_that_noises_the_feedback(settings):
    on = wheel_switches(settings, given(wheel_input="wheel_odometry", noisy_wheels="true"))
    params = node_parameters(settings, on)
    assert list(params) == ["covariance_relay", "noisy_wheel_odometry"]
    noisy = params["noisy_wheel_odometry"]
    assert noisy["noise_stddev"] == settings["wheels"]["noise"]["noise_stddev"]
    assert noisy["topic"] == settings["sensors"]["wheel_odometry"]["noisy_topic"]


def test_the_chain_for_both_wheel_inputs_has_the_relays_and_the_noise_node(settings):
    on = wheel_switches(settings, given(wheel_input="both", noisy_wheels="true"))
    params = node_parameters(settings, on)
    assert {"covariance_relay", "steer_wheel_splitter", "wheel_fl", "noisy_wheel_odometry"} <= set(
        params
    )
    quiet = node_parameters(settings, wheel_switches(settings, given(wheel_input="both")))
    assert "noisy_wheel_odometry" not in quiet and "wheel_rr" in quiet


def test_a_filter_does_not_take_both(settings):
    from rover_localization_base.rl_settings import FILTER_SWITCHES, switches

    with pytest.raises(ValueError, match="wheel_input"):
        switches(settings, FILTER_SWITCHES, given(wheel_input="both"))
