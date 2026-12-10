"""Every setting of the localisation is written in one file only."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from localisation_testing.filters import ALGORITHMS
from rover_localization_base.base_settings import default_base_path

pytestmark = pytest.mark.unit


def leaves(data, path=()):
    """The dotted names of the values of a settings file."""
    if not isinstance(data, dict):
        yield ".".join(path)
        return
    for key, value in data.items():
        yield from leaves(value, (*path, str(key)))


def own_file(package):
    path = Path(get_package_share_directory(package)) / "config" / "localization.yaml"
    return yaml.safe_load(path.read_text())


@pytest.mark.parametrize("name", ALGORITHMS)
def test_a_filters_file_repeats_nothing_of_the_base_file(name):
    with open(default_base_path()) as f:
        base = yaml.safe_load(f)
    own = own_file(ALGORITHMS[name].package)
    # high_rate is in both, with different keys: the part of the wheel chain and that of the filter
    assert not set(leaves(base)) & set(leaves(own))
    assert not set(own) & {"switches", "sources", "sensors", "navsat", "imu", "gps", "frames"}
    shared = {"use_imu", "use_gps", "noisy_wheels", "use_sim_time", "publish_tf", "wheel_chain",
              "gps_topic", "two_d_mode", "fuse", "topic", "default_variance", "odom_frame",
              "child_frame", "base_link_frame", "world_frame"}  # fmt: skip
    assert not shared & {leaf.split(".")[-1] for leaf in leaves(own)}
