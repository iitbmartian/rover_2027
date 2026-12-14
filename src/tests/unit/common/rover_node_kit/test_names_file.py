"""NamesFile: the placeholder names of a node, and the ROS arguments that start it."""

import pytest
import yaml
from rover_node_kit.launch.names_file import NamesFile

pytestmark = pytest.mark.unit


def written(path, content):
    path.write_text(yaml.safe_dump(content))
    return str(path)


def test_the_placeholders_of_a_node_map_to_its_names_and_a_rename_wins(tmp_path):
    path = written(tmp_path / "names.yaml", {"x_node": {"cmd": "cmd_vel", "out": "effort"}})
    assert NamesFile.remappings(path, "x_node") == [("cmd", "cmd_vel"), ("out", "effort")]
    assert NamesFile.remappings(path, "x_node", [("cmd_vel", "cmd_nav")]) == [
        ("cmd", "cmd_nav"),
        ("out", "effort"),
    ]


@pytest.mark.parametrize("content", [None, {"other": {"a": "b"}}, {"x_node": {"cmd": ""}}])
def test_a_missing_or_unset_entry_stops_the_start_and_names_the_file(tmp_path, content):
    path = written(tmp_path / "names.yaml", content)
    with pytest.raises(RuntimeError, match="x_node") as error:
        NamesFile.remappings(path, "x_node")
    assert path in str(error.value)


def test_the_arguments_load_each_file_then_each_name():
    assert NamesFile.cli_args(["/a.yaml", "/b.yaml"], [("cmd", "cmd_vel")]) == [
        "--ros-args",
        "--params-file",
        "/a.yaml",
        "--params-file",
        "/b.yaml",
        "-r",
        "cmd:=cmd_vel",
    ]
    assert NamesFile.cli_args([], []) == ["--ros-args"]
