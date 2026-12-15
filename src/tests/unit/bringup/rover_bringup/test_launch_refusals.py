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
        ("mobility", "extra_params", "can_adapter", "wheel_boards"),
        ("mobility", "extra_params", "drive_actuator", "wheel_boards"),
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


def test_can_true_includes_the_hardware_alone_for_the_wheels(includes):
    launch, calls = includes
    launch.can_system(FakePlan("real", can_channel="can0=vcan0,can1=vcan0"))
    assert calls == [
        (
            "rover_bringup",
            "hardware.launch.py",
            {"boards": "fr,fl,br,bl", "channel": "can0=vcan0,can1=vcan0"},
        ),
    ]


def test_the_arm_boards_join_the_hardware_and_the_old_nodes_with_arm_true(includes):
    launch, calls = includes
    launch.can_system(FakePlan("real", arm="true", board_params="boards.yaml"))
    boards = "wrist,base,shoulder,elbow"
    assert calls == [
        (
            "rover_bringup",
            "hardware.launch.py",
            {"boards": f"fr,fl,br,bl,{boards}", "params": "boards.yaml"},
        ),
        ("rover_actuators", "actuators.launch.py", {"boards": boards}),
        ("rover_sensors", "sensors.launch.py", {"boards": boards}),
    ]


def test_the_directions_go_to_the_arm_nodes(includes):
    launch, calls = includes
    plan = FakePlan("real", arm="true", actuator_directions="a.yaml", sensor_directions="s.yaml")
    launch.can_system(plan)
    assert calls[1][2] == {"boards": "wrist,base,shoulder,elbow", "actuator_directions": "a.yaml"}
    assert calls[2][2] == {"boards": "wrist,base,shoulder,elbow", "sensor_directions": "s.yaml"}


def test_can_false_starts_no_can_system(includes):
    launch, calls = includes
    assert launch.can_system(FakePlan("real", can="false")) == []
    assert calls == []


def test_can_true_on_another_target_is_refused(includes):
    launch, _ = includes
    with pytest.raises(RuntimeError, match="domain:=real"):
        launch.can_system(FakePlan("gazebo"))
