"""sim_stack.launch.py, which the simulator tests start: what it starts and when. Read from the
launch description, nothing is started."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction

pytestmark = pytest.mark.unit

PATH = Path(__file__).parents[3] / "sim" / "bringup" / "rover_bringup" / "sim_stack.launch.py"
spec = importlib.util.spec_from_file_location("sim_stack_launch", PATH)
stack = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stack)


def started(monkeypatch, **given):
    """(each include as (package, file, arguments), the other actions) with these arguments."""
    monkeypatch.setattr(
        stack, "included", lambda package, file, **args: ("include", package, file, args)
    )
    monkeypatch.setattr(stack, "Node", lambda **kw: SimpleNamespace(**kw))
    monkeypatch.setattr(
        stack, "ConfigFiles", lambda: SimpleNamespace(path=lambda name: f"/c/{name}")
    )
    entities = stack.generate_launch_description().entities
    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations.update(given)
    actions = [e for e in entities if not isinstance(e, DeclareLaunchArgument | OpaqueFunction)]
    for entity in entities:
        if isinstance(entity, OpaqueFunction):
            actions += entity.execute(context)
    return actions


def includes(actions):
    return {a[2]: a for a in actions if isinstance(a, tuple)}


def test_the_drive_starts_with_the_simulator_the_brake_and_the_gazebo_parameters(monkeypatch):
    actions = started(monkeypatch)
    seen = includes(actions)
    assert list(seen) == ["sim.launch.py", "teleop.launch.py", "mobility.launch.py"]
    assert seen["sim.launch.py"][3]["sim"] == "gazebo"
    brake = seen["teleop.launch.py"][3]
    assert (brake["input"], brake["brake"], brake["use_sim_time"]) == ("none", "true", "false")
    assert brake["params"] == "/c/mobility/parameters/gazebo.yaml"
    assert seen["mobility.launch.py"][3]["parameters"] == "gazebo"
    assert not [a for a in actions if isinstance(a, TimerAction)]  # no autonomy


def test_the_autonomy_starts_on_the_delays_pipeline_launch_had(monkeypatch):
    actions = started(monkeypatch, autonomy="true", database_path="/x.db", viz="false")
    estimators, navigation = (a for a in actions if isinstance(a, TimerAction))
    assert (estimators.period, navigation.period) == (8.0, 15.0)
    seen = includes(estimators.actions)
    assert set(seen) == {"ekf.launch.py", "slam.launch.py"}
    ekf, slam = seen["ekf.launch.py"][3], seen["slam.launch.py"][3]
    assert (ekf["publish_tf"], ekf["use_imu"], ekf["use_sim_time"]) == ("true", "true", "true")
    assert (slam["odom_source"], slam["database_path"], slam["use_sim_time"]) == (
        "ekf",
        "/x.db",
        "true",
    )
    (cloud,) = (a for a in estimators.actions if hasattr(a, "remappings"))
    assert ("cloud", "/camera/depth_points") in cloud.remappings


def test_navigation_sends_cmd_vel_nav_and_sets_the_steering_mode(monkeypatch):
    actions = started(monkeypatch, autonomy="true")
    navigation = [a for a in actions if isinstance(a, TimerAction)][1]
    nav2 = includes(navigation.actions)["navigation.launch.py"][3]
    assert nav2["cmd_vel_topic"] == "cmd_vel_nav"
    assert nav2["sim"] == "true" and nav2["use_sim_time"] == "true"
    assert nav2["limits_override"] == "/c/mobility/parameters/gazebo.yaml"
    (call,) = (a for a in navigation.actions if isinstance(a, ExecuteProcess))
    words = ["".join(part.text for part in word) for word in call.cmd]
    assert words[-3:] == [
        "mobility/set_steer_mode",
        "rover_msgs/srv/SetSteerMode",
        "{mode: ackermann}",
    ]
