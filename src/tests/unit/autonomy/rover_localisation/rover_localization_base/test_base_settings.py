"""The merge of localization_base.yaml with the own file of a filter."""

import pytest
import yaml
from rover_localization_base.base_settings import (
    default_base_path,
    gps_variances,
    load_base,
    load_library_filter,
    load_own_filter,
)

pytestmark = pytest.mark.unit

OWN = {"filter": {"rate": 50.0}, "high_rate": {"rate": 100.0}}


def write(path, data):
    path.write_text(yaml.safe_dump(data))
    return str(path)


def base_with(tmp_path, change):
    with open(default_base_path()) as f:
        base = yaml.safe_load(f)
    change(base)
    return write(tmp_path / "base.yaml", base)


def test_a_filter_gets_the_switches_the_sources_and_the_frames_of_the_base_file(tmp_path):
    def change(base):
        base["switches"]["use_imu"] = True
        base["frames"]["base"] = "rover"
        base["sensors"]["gps"]["fuse"] = ["x"]
        base["gps"]["horizontal_stddev"] = 0.2

    base = base_with(tmp_path, change)
    own = write(tmp_path / "own.yaml", OWN | {"source_options": {"imu": {"yaw_absolute": True}}})
    merged = load_own_filter(own, ("filter",), base)
    assert merged["switches"]["use_imu"] is True
    assert merged["filter"]["child_frame"] == "rover" and merged["filter"]["rate"] == 50.0
    assert merged["sources"]["gps"]["fuse"] == ["x"]
    assert merged["sources"]["gps"]["default_variance"] == gps_variances(load_base(base))[0]
    assert merged["sources"]["imu"]["yaw_absolute"] is True
    assert merged["navsat"]["imu_topic"] == merged["sources"]["imu"]["topic"]


def test_a_filter_of_robot_localization_gets_the_names_it_knows(tmp_path):
    own = write(tmp_path / "own.yaml", {"ekf": {"frequency": 30.0}, "high_rate": {}})
    merged = load_library_filter(own, "ekf")
    assert merged["ekf"]["base_link_frame"] == "base_footprint"
    assert merged["ekf"]["world_frame"] == merged["ekf"]["odom_frame"] == "odom"
    assert merged["ekf"]["two_d_mode"] is True
    assert "default_variance" not in merged["sources"]["gps"]


@pytest.mark.parametrize(
    "extra,named",
    [
        ({"switches": {"use_imu": True}}, "switches"),
        ({"sources": {}}, "sources"),
        ({"navsat": {}}, "navsat"),
        ({"filter": {"rate": 1.0, "two_d_mode": False}}, "filter.two_d_mode"),
        ({"source_options": {"gps": {"fuse": ["x"]}}}, "source_options.gps.fuse"),
    ],
)
def test_what_belongs_in_the_base_file_is_refused_in_a_filters_file(tmp_path, extra, named):
    own = write(tmp_path / "own.yaml", OWN | extra)
    with pytest.raises(ValueError, match=f"{named}.*belong in localization_base.yaml"):
        load_own_filter(own, ("filter",))


@pytest.mark.parametrize("extra", [{"filtre": {}}, {"source_options": {"radar": {}}}])
def test_an_unknown_entry_is_refused(tmp_path, extra):
    with pytest.raises(ValueError, match="unknown entries"):
        load_own_filter(write(tmp_path / "own.yaml", OWN | extra), ("filter",))


def test_a_noise_that_is_not_a_noise_is_refused(tmp_path):
    base = base_with(tmp_path, lambda b: b["gps"].update(horizontal_stddev=-1.0))
    with pytest.raises(ValueError, match="gps.horizontal_stddev"):
        load_base(base)
