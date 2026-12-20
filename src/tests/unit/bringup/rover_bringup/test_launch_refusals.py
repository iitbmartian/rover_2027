"""mobility.launch.py and joints.launch.py refuse parameter files that would be ignored: a block of
an old node."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

pytestmark = pytest.mark.unit

LAUNCH = Path(get_package_share_directory("rover_bringup")) / "launch" / "mobility.launch.py"


CLASSES = {
    "mobility": lambda launch: launch.MobilityLaunch,
    "joints": lambda launch: launch.JointsLaunch,
}


def load(name):
    path = LAUNCH.with_name(f"{name}.launch.py")
    spec = importlib.util.spec_from_file_location(name, path)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    return launch


def started(launch, name, **given):
    """The launch file's own setup, with its default arguments and what is given."""
    context = LaunchContext()
    context.launch_configurations.update(given)  # domain has no default
    for entity in launch.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    return CLASSES[name](launch)().setup, context


@pytest.mark.parametrize(
    "name,argument,block,new",
    [
        ("mobility", "extra_params", "can_adapter", "wheel_joints"),
        ("mobility", "extra_params", "drive_actuator", "wheel_joints"),
        ("joints", "params", "can_adapter", "wheel_joints"),
        ("joints", "params", "wheel_actuator", "wheel_joints"),
    ],
)
def test_a_file_with_an_old_node_block_stops_the_launch(tmp_path, name, argument, block, new):
    old = tmp_path / "old.yaml"
    old.write_text(f"{block}:\n  ros__parameters: {{brake_hold: false}}\n")
    given = {argument: str(old)}
    if name == "joints":
        given["domain"] = "hardware"
    start, context = started(load(name), name, **given)
    with pytest.raises(RuntimeError, match=new):
        start(context)


def test_the_mobility_launch_has_no_hardware_arguments():
    launch = load("mobility")
    names = {a.name for a in launch.MobilityLaunch().arguments()}
    assert not names & {"can", "can_channel", "board_params"}
    assert not hasattr(launch, "can_system")
