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


def includes(monkeypatch):
    """What each included launch file would be given, by file name."""
    seen = {}

    def record(package, launch_file, names=(), **given):
        seen[launch_file] = (list(names), given)
        return LogInfo(msg=launch_file)

    monkeypatch.setattr(pipeline, "included", record)
    pipeline.generate_launch_description()
    navigation_actions()
    return seen


def test_each_include_gets_declared_arguments_and_one_clock(monkeypatch):
    seen = includes(monkeypatch)
    assert set(seen) == {"sim.launch.py", "ekf.launch.py", "slam.launch.py", "navigation.launch.py"}
    for launch_file, (names, given) in seen.items():
        assert set(names) <= set(declared()), launch_file
        if launch_file != "sim.launch.py":
            assert given["use_sim_time"] == "true", launch_file
    assert "sim" in seen["sim.launch.py"][0]
    assert seen["navigation.launch.py"][1]["sim"] == "true"


@pytest.mark.parametrize(
    "source,expected",
    [("ekf", "true"), ("visual", "false"), ("lidar", "false"), ("ground_truth", "false")],
)
def test_the_filter_publishes_odom_only_when_it_owns_it(monkeypatch, source, expected):
    publish_tf = includes(monkeypatch)["ekf.launch.py"][1]["publish_tf"]
    context = LaunchContext()
    context.launch_configurations["odom_source"] = source
    assert publish_tf.perform(context) == expected


@pytest.mark.parametrize("name", ["use_imu", "use_gps", "noisy_wheels"])
def test_a_mistyped_flag_is_refused(name):
    assert "ture" not in declared()[name].choices
    assert {"true", "True", "1"} <= set(declared()[name].choices)


def test_the_database_is_deleted_by_default_and_odometry_is_the_filter():
    defaults = {name: default for name, default, *_ in pipeline.ARGUMENTS}
    assert defaults["delete_db_on_start"] == "true"
    assert defaults["odom_source"] == "ekf"
    assert defaults["teleop_gui"] == "false"


def navigation_actions(**values):
    context = LaunchContext()
    context.launch_configurations.update({"teleop": "false", "teleop_gui": "false", "names": "", **values})
    (timer,) = pipeline.navigation(context)
    assert isinstance(timer, TimerAction) and timer.period == pipeline.NAV2_DELAY
    return timer.actions


def test_navigation_sets_the_steering_mode_to_ackermann():
    (command,) = [a for a in navigation_actions() if isinstance(a, ExecuteProcess)]
    words = ["".join(s.perform(LaunchContext()) for s in part) for part in command.cmd]
    assert "mobility/steer_mode" in words and "{data: ackermann}" in words
    # the steering node must be connected before it is sent
    assert words[words.index("--wait-matching-subscriptions") + 1] == "1"
    assert "transient_local" in words


def test_renamed_topics_reach_navigation_and_the_estimators(tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names: {mobility/steer_mode: mobility/mode, cmd_vel: rover/cmd_vel}\n")
    (command,) = [
        a for a in navigation_actions(names=str(names)) if isinstance(a, ExecuteProcess)
    ]
    words = ["".join(s.perform(LaunchContext()) for s in part) for part in command.cmd]
    assert "mobility/mode" in words
    context = LaunchContext()
    context.launch_configurations["names"] = str(names)
    # cmd_vel is left alone, so that nothing in Nav2 skips the smoother and collision monitor
    assert len(pipeline.drive_stack_names(context)) == 1


@pytest.mark.parametrize("key", ["teleop", "teleop_gui"])
def test_teleop_with_navigation_logs_a_warning(key):
    assert not [a for a in navigation_actions() if isinstance(a, LogInfo)]
    assert [a for a in navigation_actions(**{key: "True"}) if isinstance(a, LogInfo)]
