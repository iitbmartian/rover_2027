"""NodeSettings: the arguments a composing launch file gives a package launch file."""

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from rover_node_kit.launch import node_settings
from rover_node_kit.launch.node_settings import NodeSettings

pytestmark = pytest.mark.unit


def context(**given):
    """A launch context with the defaults of the four arguments, and what is given."""
    ctx = LaunchContext()
    for argument in NodeSettings.arguments():
        assert isinstance(argument, DeclareLaunchArgument)
        argument.execute(ctx)
    ctx.launch_configurations.update(given)
    return ctx


def test_the_defaults_add_nothing_and_use_wall_time():
    settings = NodeSettings.read(context())
    assert settings.parameters(["own.yaml"]) == ["own.yaml", {"use_sim_time": False}]
    assert settings.renames == ()


def test_files_come_after_the_own_ones_and_the_late_ones_after_the_clock():
    settings = NodeSettings.read(context(params="a.yaml, b.yaml", late_params="late.yaml"))
    assert settings.parameters(["own.yaml"]) == [
        "own.yaml",
        "a.yaml",
        "b.yaml",
        {"use_sim_time": False},
        "late.yaml",
    ]


def test_the_clock_is_a_flag():
    assert NodeSettings.read(context(use_sim_time="true")).use_sim_time is True
    with pytest.raises(RuntimeError, match="use_sim_time"):
        NodeSettings.read(context(use_sim_time="auto"))


def test_a_names_file_gives_the_renames_that_change_something(tmp_path):
    path = tmp_path / "names.yaml"
    path.write_text(yaml.safe_dump({"names": {"cmd_vel": "rover/cmd_vel", "joy": "joy"}}))
    assert NodeSettings.read(context(names=str(path))).renames == (("cmd_vel", "rover/cmd_vel"),)


def test_the_renames_of_configs_reach_every_launch_file_and_a_names_file_wins(
    monkeypatch, tmp_path
):
    shared, own = tmp_path / "shared.yaml", tmp_path / "own.yaml"
    shared.write_text(yaml.safe_dump({"names": {"safety/brake": "stop", "cmd_vel": "a"}}))
    own.write_text(yaml.safe_dump({"names": {"cmd_vel": "b"}}))
    monkeypatch.setattr(node_settings.ConfigFiles, "path", lambda self, name: shared)
    assert dict(NodeSettings.read(context()).renames) == {"safety/brake": "stop", "cmd_vel": "a"}
    renames = dict(NodeSettings.read(context(names=str(own))).renames)
    assert renames == {"safety/brake": "stop", "cmd_vel": "b"}


def test_a_names_file_with_a_name_the_code_does_not_have_is_refused(tmp_path):
    path = tmp_path / "names.yaml"
    path.write_text(yaml.safe_dump({"names": {"cmd_val": "x", "cmd_vel": "y"}}))
    with pytest.raises(RuntimeError, match="cmd_val"):
        NodeSettings.refuse_unknown_names(str(path))


def test_a_names_file_of_known_names_and_no_file_pass(tmp_path):
    path = tmp_path / "names.yaml"
    path.write_text(yaml.safe_dump({"names": {"cmd_vel": "rover/cmd_vel"}}))
    NodeSettings.refuse_unknown_names(str(path))
    NodeSettings.refuse_unknown_names("")
