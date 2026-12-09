"""can_hardware.launch.py hands every board node the directions.yaml of its side, and it and
mobility.launch.py refuse parameter files that would be ignored."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

pytestmark = pytest.mark.unit

LAUNCH = Path(get_package_share_directory("rover_bringup")) / "launch" / "can_hardware.launch.py"


@pytest.mark.parametrize("side,other", [("actuator", "sensor"), ("sensor", "actuator")])
def test_a_board_node_gets_the_directions_of_its_side(side, other):
    spec = importlib.util.spec_from_file_location("can_hardware", LAUNCH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    context = LaunchContext()
    context.launch_configurations.update(
        topics="names",
        arm_params="settings",
        channel="",
        boards="",
        actuator_directions="actuator_file",
        sensor_directions="sensor_file",
    )
    files = launch.parameters_of(context, f"wrist_{side}", "arm_params")
    assert files[:3] == ["names", "settings", f"{side}_file"]
    assert files[3].endswith(f"wrist_{side}.yaml")
    assert f"{other}_file" not in files
    bus = launch.parameters_of(context, "can_bus", "arm_params")
    assert bus[:2] == ["names", "settings"]
    assert f"{side}_file" not in bus


def load(name):
    path = LAUNCH.with_name(f"{name}.launch.py")
    spec = importlib.util.spec_from_file_location(name, path)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    return launch


def started(launch, **given):
    """The launch file's own setup, with its default arguments and what is given."""
    context = LaunchContext()
    context.launch_configurations.update(given)  # domain has no default
    for entity in launch.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    return getattr(launch, "start", None) or launch.setup, context


@pytest.mark.parametrize(
    "name,argument,block,new",
    [
        ("can_hardware", "arm_params", "odrive", "odrive_actuator or odrive_sensor"),
        ("can_hardware", "wheel_params", "wheel", "wheel_actuator or wheel_sensor"),
        ("mobility", "extra_params", "can_adapter", "drive_actuator or drive_sensor"),
    ],
)
def test_a_file_with_an_old_node_block_stops_the_launch(tmp_path, name, argument, block, new):
    old = tmp_path / "old.yaml"
    old.write_text(f"{block}:\n  ros__parameters: {{estop_brake: false}}\n")
    given = {argument: str(old)}
    if name == "mobility":
        given["domain"] = "real"
    start, context = started(load(name), **given)
    with pytest.raises(RuntimeError, match=new):
        start(context)


@pytest.mark.parametrize(
    "name,argument,content",
    [
        ("can_hardware", "sensor_directions", "wheel_sensor: {fl: {swap_limit_switch: true}}"),
        ("can_hardware", "actuator_directions", "wrist_actuator: {vel_x: {invert: true}}"),
        ("mobility", "actuator_directions", "drive_actuator: {joints: {fl_stear: {invert: true}}}"),
        ("mobility", "sensor_directions", "drive_sensor: {wheels: {fx: {invert: true}}}"),
    ],
)
def test_a_misspelt_direction_stops_the_launch(tmp_path, name, argument, content):
    path = tmp_path / "directions.yaml"
    node, settings = content.split(": ", 1)
    path.write_text(f"{node}: {{ros__parameters: {settings}}}\n")
    given = {argument: str(path)}
    if name == "mobility":
        given["domain"] = "real"
    start, context = started(load(name), **given)
    with pytest.raises(RuntimeError, match="not a setting of"):
        start(context)
