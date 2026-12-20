"""teleop.launch.py starts the brake and the one input chosen, with the files of its device, and for
the joystick includes the launch file of rover_joy."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_teleop")) / "launch" / "teleop.launch.py"


def load():
    spec = importlib.util.spec_from_file_location("teleop_launch", PATH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    return launch


class PathSource(PythonLaunchDescriptionSource):
    """A launch file source that keeps its path. Before the file is loaded, `location` holds a
    substitution in some versions of launch."""

    def __init__(self, path):
        self.path = path
        super().__init__(path)


def run(monkeypatch, **given):
    """({node name: the arguments of its Node action}, [the IncludeLaunchDescription actions])."""
    launch = load()
    seen = {}
    monkeypatch.setattr(launch, "PythonLaunchDescriptionSource", PathSource)
    monkeypatch.setattr(launch, "Node", lambda **kw: seen.setdefault(kw["name"], kw))
    entities = launch.generate_launch_description().entities
    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations.update(given)
    included = []
    for entity in entities:
        if isinstance(entity, OpaqueFunction):
            included += [
                a for a in entity.execute(context) or [] if isinstance(a, IncludeLaunchDescription)
            ]
    return seen, included


def started(monkeypatch, **given):
    return run(monkeypatch, **given)[0]


def files(node):
    return [Path(p).name for p in node["parameters"] if isinstance(p, str)]


def test_input_offers_the_three_inputs_and_none_and_starts_with_the_keyboard():
    argument = next(
        e
        for e in load().generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument) and e.name == "input"
    )
    assert argument.choices == ["keyboard", "keyboard_terminal", "joy", "none"]
    assert argument.default_value[0].text == "keyboard"


@pytest.mark.parametrize(
    "kind,name",
    [
        ("keyboard", "teleop_rover_gui"),
        ("keyboard_terminal", "teleop_rover"),
        ("joy", "teleop_joy"),
    ],
)
def test_each_input_starts_the_brake_then_one_teleop_node_and_nothing_else(monkeypatch, kind, name):
    assert list(started(monkeypatch, input=kind)) == ["brake", name]


def test_without_an_input_the_brake_runs_alone(monkeypatch):
    nodes, included = run(monkeypatch, input="none")
    assert list(nodes) == ["brake"] and included == []


def test_the_brake_is_left_out_where_another_computer_runs_it(monkeypatch):
    assert list(started(monkeypatch, input="joy", brake="false")) == ["teleop_joy"]


def test_the_brake_comes_back_when_it_dies_with_the_limits_then_its_file(monkeypatch):
    node = started(monkeypatch, input="none", params="/a/one.yaml, /a/two.yaml")["brake"]
    assert (node["package"], node["executable"]) == ("rover_teleop", "brake")
    assert node["respawn"] is True
    assert files(node) == ["limits.yaml", "brake.yaml", "one.yaml", "two.yaml"]
    assert node["parameters"][-1] == {"use_sim_time": False}


def test_the_keyboard_includes_no_joystick_launch_file(monkeypatch):
    assert run(monkeypatch, input="keyboard")[1] == []


def test_joy_includes_the_launch_file_of_rover_joy_with_the_arguments_it_was_given(monkeypatch):
    _, included = run(monkeypatch, input="joy", params="/a/one.yaml", use_sim_time="true")
    assert len(included) == 1
    source = included[0].launch_description_source
    assert Path(source.path).name == "joy.launch.py" and "rover_joy" in source.path
    context = LaunchContext()
    # launch_arguments holds plain strings or substitutions, as it was given; execute() normalizes
    given = {
        perform_substitutions(context, normalize_to_list_of_substitutions(key)): (
            perform_substitutions(context, normalize_to_list_of_substitutions(value))
        )
        for key, value in included[0].launch_arguments
    }
    assert given["params"] == "/a/one.yaml" and given["use_sim_time"] == "true"
    assert set(given) == {"params", "late_params", "names", "use_sim_time"}


def test_the_joystick_node_loads_the_joystick_files_and_the_keyboard_the_keyboard_files(
    monkeypatch,
):
    joy = files(started(monkeypatch, input="joy")["teleop_joy"])
    keys = files(started(monkeypatch, input="keyboard")["teleop_rover_gui"])
    common = ["limits.yaml", "names.yaml", "operator.yaml", "drive.yaml"]
    assert joy == [*common, "xbox.yaml"]
    assert keys == [*common, "keyboard.yaml"]


def test_joy_yaml_is_not_loaded_by_the_teleop(monkeypatch):
    assert "joy.yaml" not in files(started(monkeypatch, input="joy")["teleop_joy"])


def test_every_node_runs_on_wall_time_unless_told(monkeypatch):
    node = started(monkeypatch, input="joy")["teleop_joy"]
    assert node["parameters"][-1] == {"use_sim_time": False}


def test_the_terminal_keyboard_runs_in_the_terminal_given(monkeypatch):
    node = started(monkeypatch, input="keyboard_terminal", keyboard_prefix="xterm -e")[
        "teleop_rover"
    ]
    assert node["prefix"] == "xterm -e"


def test_the_window_has_no_terminal_prefix(monkeypatch):
    assert started(monkeypatch, input="keyboard")["teleop_rover_gui"]["prefix"] is None


def test_params_load_last_before_the_clock(monkeypatch):
    node = started(monkeypatch, params="/a/one.yaml")["teleop_rover_gui"]
    assert Path(node["parameters"][-2]).name == "one.yaml"


def test_a_renamed_topic_reaches_the_node(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names: {cmd_vel_teleop: cmd_vel_operator}\n", encoding="utf-8")
    node = started(monkeypatch, input="keyboard", names=str(names))["teleop_rover_gui"]
    assert ("cmd_vel_teleop", "cmd_vel_operator") in node["remappings"]


def test_a_renamed_brake_reaches_the_brake_and_the_input(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names: {safety/brake: rover/brake}\n", encoding="utf-8")
    nodes = started(monkeypatch, input="keyboard", names=str(names))
    for node in nodes.values():
        assert ("safety/brake", "rover/brake") in node["remappings"]
