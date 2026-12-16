"""mobility.launch.py refuses parameter files that would be ignored: a block of an old node, a
direction that does not exist. The board launch files do the same, see the tests of rover_actuators
and rover_sensors."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

pytestmark = pytest.mark.unit

LAUNCH = Path(get_package_share_directory("rover_bringup")) / "launch" / "mobility.launch.py"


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
        ("mobility", "extra_params", "can_adapter", "drive_actuator or drive_sensor"),
    ],
)
def test_a_file_with_an_old_node_block_stops_the_launch(tmp_path, name, argument, block, new):
    old = tmp_path / "old.yaml"
    old.write_text(f"{block}:\n  ros__parameters: {{brake_hold: false}}\n")
    given = {argument: str(old)}
    if name == "mobility":
        given["domain"] = "real"
    start, context = started(load(name), **given)
    with pytest.raises(RuntimeError, match=new):
        start(context)


@pytest.mark.parametrize(
    "name,argument,content",
    [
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


class FakePlan:
    """The part of the launch's Plan that can_system reads."""

    def __init__(self, domain, **given):
        self.domain = domain
        self._given = {
            "can": "true",
            "can_channel": "",
            "board_params": "",
            "arm": "false",
            "actuator_directions": "",
            **given,
        }
        self._given.setdefault("sensor_directions", "")

    def value(self, name):
        return self._given[name]

    def on(self, name):
        return self._given[name] == "true"


@pytest.fixture
def includes(monkeypatch):
    """The launches the mobility launch includes for the CAN system: (package, file, arguments)."""
    launch = load("mobility")
    calls = []
    monkeypatch.setattr(
        launch, "include", lambda package, file, **args: calls.append((package, file, args))
    )
    return launch, calls


def test_can_true_includes_the_hardware_and_the_old_board_launch_files_of_the_real_rover(includes):
    launch, calls = includes
    launch.can_system(FakePlan("real", can_channel="can0=vcan0,can1=vcan0"))
    assert calls == [
        (
            "rover_bringup",
            "hardware.launch.py",
            {"boards": "fr,fl,br,bl", "channel": "can0=vcan0,can1=vcan0"},
        ),
        ("rover_actuators", "actuators.launch.py", {}),
        ("rover_sensors", "sensors.launch.py", {}),
    ]


def test_the_arm_boards_join_the_hardware_with_arm_true(includes):
    launch, calls = includes
    launch.can_system(FakePlan("real", arm="true", board_params="boards.yaml"))
    assert calls[0][2] == {
        "boards": "fr,fl,br,bl,wrist,base,shoulder,elbow",
        "params": "boards.yaml",
    }


def test_the_directions_of_the_adapter_go_to_the_board_nodes_too(includes):
    launch, calls = includes
    launch.can_system(FakePlan("real", actuator_directions="a.yaml", sensor_directions="s.yaml"))
    assert calls[1][2] == {"actuator_directions": "a.yaml"}
    assert calls[2][2] == {"sensor_directions": "s.yaml"}


def test_can_false_starts_no_can_system(includes):
    launch, calls = includes
    assert launch.can_system(FakePlan("real", can="false")) == []
    assert calls == []


def test_can_true_on_another_target_is_refused(includes):
    launch, _ = includes
    with pytest.raises(RuntimeError, match="domain:=real"):
        launch.can_system(FakePlan("gazebo"))
