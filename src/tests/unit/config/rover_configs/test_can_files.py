"""LaunchFiles finds the settings files of configs/can that can.launch.py and the CAN tools use."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import LaunchFiles  # noqa: E402

pytestmark = pytest.mark.unit

FILES = {
    "topics": "names.yaml",
    "can_params": "driver.yaml",
    "manager_params": "manager.yaml",
    "supervisor_params": "supervisor.yaml",
    "aggregator_params": "aggregator.yaml",
}


@pytest.mark.parametrize(("argument", "name"), FILES.items())
def test_a_launch_argument_left_empty_takes_its_file_of_configs_can(argument, name):
    path = Path(LaunchFiles.can_file(argument))
    assert path.name == name and path.is_file() and path.parent.name == "can"


def test_an_argument_that_names_no_settings_file_is_refused():
    with pytest.raises(KeyError):
        LaunchFiles.can_file("buses")


def test_the_values_of_the_launch_are_in_configs_can():
    values = LaunchFiles.can_launch()
    assert values["respawn_delay"] > 0
    assert values["container"]


def test_the_node_of_a_settings_file_is_its_one_block():
    assert LaunchFiles.node_of(LaunchFiles.can_file("supervisor_params")) == "can_supervisor"
    with pytest.raises(ValueError, match="one node"):
        LaunchFiles.node_of(LaunchFiles.can_file("topics"))
