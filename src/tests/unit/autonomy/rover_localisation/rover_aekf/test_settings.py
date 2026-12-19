"""config/localization.yaml: what it gives the node and what the switches change. That the node
declares every name of it is tested with the node."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_aekf.settings import load, node_parameters
from rover_localization_base.rl_settings import FILTER_SWITCHES, switches

pytestmark = pytest.mark.unit

FILE = Path(get_package_share_directory("rover_aekf")) / "config" / "localization.yaml"


@pytest.fixture
def settings():
    return load(FILE)


def on(settings, **given):
    return switches(settings, FILTER_SWITCHES, {k: str(v) for k, v in given.items()})


def test_the_names_are_flat_and_the_lists_of_states_are_one_text(settings):
    params = node_parameters(settings, on(settings, use_imu=True, use_gps=True))
    assert all(
        isinstance(k, str) and "." in k or k.startswith(("use_", "publish_", "wheel_input"))
        for k in params
    )
    words = {"y", "n", "yes", "no", "on", "off", "true", "false"}  # ROS reads these as booleans
    items = [i for v in params.values() if isinstance(v, list) for i in v]
    assert not words & ({v for v in params.values() if isinstance(v, str)} | set(items))


def test_the_fused_states_are_named_texts(settings):
    params = node_parameters(settings, on(settings, use_imu=True, use_gps=True))
    assert params["sources.wheels.fuse"] == "vx,vy,vz"
    assert params["sources.imu.fuse"] == "roll,pitch,vroll,vpitch,vyaw"
    assert params["sources.gps.fuse"] == "x,y"


def test_the_values_come_from_the_base_file_and_this_one(settings):
    params = node_parameters(settings, on(settings))
    assert (
        params["filter.odom_frame"] == "odom" and params["filter.child_frame"] == "base_footprint"
    )
    assert params["use_sim_time"] is False and params["publish_tf"] is True
    assert params["sources.gps.default_variance"] == pytest.approx(0.0005)  # 0.0001 + 0.02^2


def test_the_switches_decide_the_sources_and_the_rate(settings):
    flat = node_parameters(settings, on(settings))
    assert flat["filter.two_d_mode"] is True and not flat["use_imu"]
    assert "sources.imu.two_d_mode" not in flat
    imu = node_parameters(settings, on(settings, use_imu=True, high_rate=True))
    assert imu["filter.two_d_mode"] is False and imu["filter.rate"] == 100.0
    assert imu["use_imu"] is True


def test_a_file_without_its_section_is_refused(tmp_path):
    data = yaml.safe_load(FILE.read_text())
    data.pop("filter")
    path = tmp_path / "no_filter.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="lacks"):
        load(path)
    with pytest.raises(ValueError, match="cannot read"):
        load(tmp_path / "missing.yaml")


def test_a_key_of_the_base_file_is_refused_here(tmp_path):
    data = yaml.safe_load(FILE.read_text())
    data["switches"] = {"use_imu": True}
    path = tmp_path / "repeats.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="belong in localization_base.yaml"):
        load(path)


def test_wheel_odometry_replaces_the_wheels_and_the_other_sensors_follow_the_switches(settings):
    params = node_parameters(
        settings, on(settings, wheel_input="wheel_odometry", use_imu=True, use_gps=True)
    )
    assert params["wheel_input"] == "wheel_odometry"
    assert (params["use_imu"], params["use_gps"]) == (True, True)
    assert params["sources.body_yaw.topic"] == "mobility/wheel_odom"
    assert params["sources.body_yaw.fuse"] == "vx,vy,vyaw"
    assert not any(key.startswith("sources.wheel_odometry") for key in params)


def test_individual_wheels_keep_the_yaw_rate_of_the_drive_stack_only(settings):
    params = node_parameters(settings, on(settings))
    assert params["wheel_input"] == "individual_wheels"
    assert params["sources.body_yaw.topic"] == "mobility/wheel_odom"
    assert params["sources.body_yaw.fuse"] == "vyaw"


def test_wheel_odometry_with_noisy_wheels_reads_the_noisy_copy(settings):
    params = node_parameters(
        settings, on(settings, wheel_input="wheel_odometry", noisy_wheels=True)
    )
    assert params["sources.body_yaw.topic"] == "wheel_odom/noisy"
