"""localisation_testing.launch.py and localisation_testing_unity.launch.py start the window with the
test domain and the results folder given. Read from the launch descriptions: the window needs a
display, so it is not opened."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext

pytestmark = pytest.mark.unit

FILES = Path(get_package_share_directory("localisation_testing")) / "launch"


def window_of(file_name, **given):
    spec = importlib.util.spec_from_file_location(file_name.split(".")[0], FILES / file_name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(given)
    (node,) = module.window(context)
    arguments = [
        "".join(getattr(part, "text", "") for part in argument) for argument in node.cmd[1:]
    ]
    return node, arguments


def test_the_gazebo_window_gets_the_domain_and_the_results_folder():
    node, arguments = window_of(
        "localisation_testing.launch.py", output_dir="/tmp/results", test_domain="73"
    )
    assert (node.node_package, node.node_executable) == (
        "localisation_testing",
        "localisation_gui.py",
    )
    assert arguments[:4] == ["--domain", "73", "--out", "/tmp/results"]
    assert "--simulator" not in arguments


def test_the_results_folder_is_left_to_the_window_when_none_is_given():
    _, arguments = window_of("localisation_testing.launch.py", output_dir="", test_domain="80")
    assert arguments[:2] == ["--domain", "80"]
    assert "--out" not in arguments


def test_the_unity_window_gets_the_simulator_and_the_address():
    node, arguments = window_of(
        "localisation_testing_unity.launch.py", output_dir="", test_domain="73", ros_ip="10.0.0.5"
    )
    assert arguments[:4] == ["--simulator", "unity", "--domain", "73"]
    ((name, value),) = (
        ["".join(part.text for part in side) for side in pair] for pair in node.additional_env
    )
    assert (name, value) == ("UNITY_ROS_IP", "10.0.0.5")
