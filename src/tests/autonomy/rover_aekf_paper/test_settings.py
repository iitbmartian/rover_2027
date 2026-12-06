"""config/localization.yaml: what it gives the node, what the switches change, what is refused."""

import dataclasses
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_aekf_paper.paper_law import Adaptation
from rover_aekf_paper.settings import DEFAULTS, estimator_from, load, node_parameters
from rover_localization_base.rl_settings import FILTER_SWITCHES, switches

pytestmark = pytest.mark.unit

# the variances the base file gives as noise, so no default of the node has to repeat them
COMPUTED = ("sources.gps.default_variance", "sources.imu.default_variance")

FILE = Path(get_package_share_directory("rover_aekf_paper")) / "config" / "localization.yaml"


@pytest.fixture
def settings():
    return load(FILE)


def on(settings, **given):
    return switches(settings, FILTER_SWITCHES, {k: str(v) for k, v in given.items()})


def test_the_file_names_only_declared_parameters_with_the_type_of_their_default(settings):
    for flags in ({}, {"use_imu": True, "use_gps": True, "high_rate": True}):
        params = node_parameters(settings, on(settings, **flags))
        assert sorted(set(params) - set(DEFAULTS)) == ["use_sim_time"]
        wrong = {
            k: (v, DEFAULTS[k])
            for k, v in params.items()
            if k in DEFAULTS and type(v) is not type(DEFAULTS[k])
        }
        assert wrong == {}  # a number that YAML read as text, an integer for a decimal
        assert set(DEFAULTS) <= set(params)
        words = {"y", "n", "yes", "no", "on", "off", "true", "false"}  # ROS reads these as booleans
        items = [i for v in params.values() if isinstance(v, list) for i in v]
        assert not words & ({v for v in params.values() if isinstance(v, str)} | set(items))


def test_the_file_repeats_the_defaults_of_the_node(settings):
    params = node_parameters(settings, on(settings, use_imu=True, use_gps=True))
    different = {
        k: (v, DEFAULTS[k]) for k, v in params.items() if k in DEFAULTS and v != DEFAULTS[k]
    }
    # only what a switch decides, and what is computed from the noise of the base file, differs
    assert set(different) <= {"use_imu", "use_gps", "filter.two_d_mode", *COMPUTED}


def test_the_adaptation_section_has_every_field_of_the_law(settings):
    assert set(settings["adaptation"]) == {f.name for f in dataclasses.fields(Adaptation)}


def test_the_imu_turns_two_d_mode_off_and_high_rate_sets_the_rate(settings):
    flat = node_parameters(settings, on(settings))
    assert flat["filter.two_d_mode"] is True and flat["filter.rate"] == 50.0
    assert not flat["use_imu"] and "sources.imu.two_d_mode" not in flat
    imu = node_parameters(settings, on(settings, use_imu=True, high_rate=True))
    assert imu["filter.two_d_mode"] is False and imu["filter.rate"] == 100.0
    assert imu["publish_tf"] is True


def test_the_estimator_has_the_sources_the_switches_ask_for(settings):
    def names(**flags):
        p = DEFAULTS | node_parameters(settings, on(settings, **flags))
        return sorted(estimator_from(p).sources)

    base = ["body_yaw", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]
    assert names() == base
    assert names(use_imu=True) == sorted([*base, "imu_orientation", "imu_rates"])
    assert names(use_gps=True) == sorted([*base, "gps"])


@pytest.mark.parametrize(
    "edit,message",
    [
        (lambda p: p.update({"filter.process_noise_diagonal": [0.1] * 11}), "process noise"),
        (lambda p: p.update({"sources.wheels.fuse": "vx,speed"}), "unknown states"),
        (lambda p: p.update({"adaptation.alpha": 1.0}), "alpha"),
    ],
)
def test_a_wrong_parameter_is_refused_by_name(settings, edit, message):
    p = DEFAULTS | node_parameters(settings, on(settings))
    edit(p)
    with pytest.raises(ValueError, match=message):
        estimator_from(p)


def test_a_file_without_a_section_is_refused(tmp_path):
    data = yaml.safe_load(FILE.read_text())
    data.pop("adaptation")
    path = tmp_path / "no_adaptation.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="lacks"):
        load(path)
