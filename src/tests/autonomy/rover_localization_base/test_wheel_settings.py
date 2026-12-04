"""config/wheel_odometry.yaml: what each switch changes, and that a wrong entry is refused."""

import copy
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_localization_base.rl_launch import flag
from rover_localization_base.wheel_settings import (
    load_wheel_settings,
    node_parameters,
    wheel_switches,
)

pytestmark = pytest.mark.unit

FILE = (
    Path(get_package_share_directory("rover_localization_base")) / "config" / "wheel_odometry.yaml"
)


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
    assert on == {"noisy_wheels": False, "high_rate": False, "use_sim_time": False}
    nodes = node_parameters(settings, on)
    assert sorted(nodes) == sorted(
        ["covariance_relay", "steer_wheel_splitter", "wheel_body_velocity", *WHEELS]
    )
    assert nodes["steer_wheel_splitter"]["min_dt"] == 0.01
    assert [nodes[w]["wheel"] for w in WHEELS] == list(WHEELS)
    assert all("noise_stddev" not in nodes[w] for w in WHEELS)
    assert nodes["wheel_body_velocity"]["use_sim_time"] is False


def test_a_launch_argument_wins_over_the_file_and_an_empty_one_does_not(settings):
    on = wheel_switches(settings, given(noisy_wheels="True", high_rate="", use_sim_time="1"))
    assert on == {"noisy_wheels": True, "high_rate": False, "use_sim_time": True}
    with pytest.raises(ValueError, match="true or false"):
        wheel_switches(settings, given(noisy_wheels="maybe"))
    with pytest.raises(ValueError, match="unknown switch"):
        wheel_switches(settings, given(use_imu="true"))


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
