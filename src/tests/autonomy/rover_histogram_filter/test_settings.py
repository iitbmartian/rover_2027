"""config/localization.yaml: what it gives the node, and what is refused."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_histogram_filter.grid import GridSettings
from rover_histogram_filter.settings import DEFAULTS, load, node_parameters
from rover_localization_base.rl_settings import FILTER_SWITCHES, switches

pytestmark = pytest.mark.unit

# the variances the base file gives as noise, so no default of the node has to repeat them
COMPUTED = ("sources.gps.default_variance", "sources.imu.default_variance")

FILE = Path(get_package_share_directory("rover_histogram_filter")) / "config" / "localization.yaml"


@pytest.fixture
def settings():
    return load(FILE)


def on(settings, **given):
    return switches(settings, FILTER_SWITCHES, {k: str(v) for k, v in given.items()})


def test_the_file_gives_exactly_the_declared_parameters_with_their_types(settings):
    for flags in ({}, {"use_imu": True, "use_gps": True, "high_rate": True}):
        params = node_parameters(settings, on(settings, **flags))
        assert sorted(set(params) - set(DEFAULTS)) == ["use_sim_time"]
        assert set(DEFAULTS) <= set(params)
        wrong = {
            k: (v, DEFAULTS[k])
            for k, v in params.items()
            if k in DEFAULTS and type(v) is not type(DEFAULTS[k])
        }
        assert wrong == {}  # a number that YAML read as text, an integer for a decimal


def test_the_file_repeats_the_defaults_of_the_node(settings):
    params = node_parameters(settings, on(settings, use_imu=True, use_gps=True))
    different = {k for k, v in params.items() if k in DEFAULTS and v != DEFAULTS[k]}
    assert different <= {"use_imu", "use_gps", *COMPUTED}


def test_the_grid_section_has_every_setting_of_the_grid(settings):
    assert set(settings["grid"]) == set(GridSettings.__dataclass_fields__)


def test_high_rate_sets_the_prediction_rate(settings):
    assert node_parameters(settings, on(settings))["filter.rate"] == 20.0
    assert node_parameters(settings, on(settings, high_rate=True))["filter.rate"] == 50.0


def test_a_file_without_a_section_is_refused(tmp_path):
    data = yaml.safe_load(FILE.read_text())
    data.pop("grid")
    path = tmp_path / "no_grid.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="lacks"):
        load(path)
