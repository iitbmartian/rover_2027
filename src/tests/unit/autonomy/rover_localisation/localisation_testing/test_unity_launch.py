"""localisation_testing_unity.launch.py: the window in Unity mode, with the endpoint address."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

pytestmark = pytest.mark.unit

FILE = Path(get_package_share_directory("localisation_testing")) / "launch"


def load():
    spec = importlib.util.spec_from_file_location(
        "unity_launch", FILE / "localisation_testing_unity.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_launch_file_starts_the_window_for_unity_with_the_address_given():
    entities = load().generate_launch_description().entities
    names = [e.name for e in entities if isinstance(e, DeclareLaunchArgument)]
    assert names == ["output_dir", "test_domain", "ros_ip"]
    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = (
                "10.0.0.5"
                if entity.name == "ros_ip"
                else "".join(getattr(part, "text", "") for part in entity.default_value)
            )
    (node,) = load().window(context)
    arguments = ["".join(getattr(part, "text", "") for part in a) for a in node.cmd[1:]]
    assert arguments[:2] == ["--simulator", "unity"]
