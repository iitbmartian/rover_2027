"""What the pipeline launch file starts, read from its description without running it."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, TimerAction

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_bringup")) / "launch" / "pipeline.launch.py"
spec = importlib.util.spec_from_file_location("pipeline_launch", PATH)
pipeline = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pipeline)


def declared():
    entities = pipeline.generate_launch_description().entities
    return {a.name: a for a in entities if isinstance(a, DeclareLaunchArgument)}


def test_every_argument_is_declared():
    assert set(declared()) == {name for name, *_ in pipeline.ARGUMENTS}


def test_the_database_is_deleted_by_default_and_odometry_is_the_filter():
    defaults = {name: default for name, default, *_ in pipeline.ARGUMENTS}
    assert defaults["delete_db_on_start"] == "true"
    assert defaults["odom_source"] == "ekf"
    assert defaults["teleop_gui"] == "false"


def navigation_actions(**values):
    context = LaunchContext()
    context.launch_configurations.update({"teleop": "false", "teleop_gui": "false", **values})
    (timer,) = pipeline.navigation(context)
    assert isinstance(timer, TimerAction) and timer.period == pipeline.NAV2_DELAY
    return timer.actions


def test_navigation_sets_the_steering_mode_to_ackermann():
    (command,) = [a for a in navigation_actions() if isinstance(a, ExecuteProcess)]
    words = ["".join(s.perform(LaunchContext()) for s in part) for part in command.cmd]
    assert "rover/steer_mode" in words and "{data: ackermann}" in words
    assert "transient_local" in words


@pytest.mark.parametrize("key", ["teleop", "teleop_gui"])
def test_teleop_with_navigation_logs_a_warning(key):
    assert not [a for a in navigation_actions() if isinstance(a, LogInfo)]
    assert [a for a in navigation_actions(**{key: "True"}) if isinstance(a, LogInfo)]
