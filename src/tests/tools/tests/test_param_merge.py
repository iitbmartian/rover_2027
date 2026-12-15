"""Merge rules of param_dump: file order, wildcard blocks, nested keys, inline values."""

import sys
from pathlib import Path

import pytest
import yaml

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS / "param_dump"))
from dump_merge import ParamMerger  # noqa: E402

pytestmark = pytest.mark.unit


def write(folder, name, blocks):
    path = folder / name
    path.write_text(yaml.safe_dump(blocks), encoding="utf-8")
    return str(path)


def values(merged):
    return {name: entry["value"] for name, entry in merged.items()}


def test_a_later_file_wins(tmp_path):
    first = write(tmp_path, "a.yaml", {"brake": {"ros__parameters": {"x": 1, "y": 1}}})
    second = write(tmp_path, "b.yaml", {"brake": {"ros__parameters": {"y": 2}}})
    merged = ParamMerger().merge("brake", [first, second])
    assert values(merged) == {"x": 1, "y": 2}
    assert merged["x"]["origin"].endswith("a.yaml")
    assert merged["y"]["origin"].endswith("b.yaml")


def test_a_wildcard_block_reaches_every_node(tmp_path):
    path = write(tmp_path, "limits.yaml", {"/**": {"ros__parameters": {"max_speed": 3.0}}})
    assert values(ParamMerger().merge("wheel_controller", [path])) == {"max_speed": 3.0}


def test_a_node_block_beats_the_wildcard_block_of_the_same_file(tmp_path):
    blocks = {
        "brake": {"ros__parameters": {"max_speed": 1.0}},
        "/**": {"ros__parameters": {"max_speed": 3.0, "other": 5}},
    }
    merged = ParamMerger().merge("brake", [write(tmp_path, "f.yaml", blocks)])
    assert values(merged) == {"max_speed": 1.0, "other": 5}


def test_a_wildcard_of_a_later_file_beats_the_node_block_of_an_earlier_one(tmp_path):
    first = write(tmp_path, "a.yaml", {"brake": {"ros__parameters": {"v": 1}}})
    second = write(tmp_path, "b.yaml", {"/**": {"ros__parameters": {"v": 2}}})
    assert values(ParamMerger().merge("brake", [first, second])) == {"v": 2}


def test_node_names_match_with_and_without_a_slash(tmp_path):
    path = write(tmp_path, "f.yaml", {"/brake": {"ros__parameters": {"a": 1}}})
    assert values(ParamMerger().merge("brake", [path])) == {"a": 1}
    path = write(tmp_path, "g.yaml", {"brake": {"ros__parameters": {"a": 2}}})
    assert values(ParamMerger().merge("/brake", [path])) == {"a": 2}


def test_blocks_of_other_nodes_are_ignored(tmp_path):
    path = write(tmp_path, "f.yaml", {"other": {"ros__parameters": {"a": 1}}})
    assert ParamMerger().merge("brake", [path]) == {}


def test_a_namespace_wildcard_matches_by_pattern(tmp_path):
    blocks = {"/rover/**": {"ros__parameters": {"a": 1}}, "/*": {"ros__parameters": {"b": 2}}}
    path = write(tmp_path, "f.yaml", blocks)
    assert values(ParamMerger().merge("brake", [path])) == {"b": 2}
    assert values(ParamMerger().merge("brake", [path], namespace="/rover")) == {"a": 1}


def test_nested_values_become_dotted_names(tmp_path):
    path = write(tmp_path, "f.yaml", {"brake": {"ros__parameters": {"qos": {"depth": 5}}}})
    assert values(ParamMerger().merge("brake", [path])) == {"qos.depth": 5}


def test_an_inline_dict_is_a_launch_value(tmp_path):
    path = write(tmp_path, "f.yaml", {"brake": {"ros__parameters": {"use_sim_time": False}}})
    merged = ParamMerger().merge("brake", [path, {"use_sim_time": True}])
    assert merged["use_sim_time"]["value"] is True
    assert merged["use_sim_time"]["origin"] == "launch argument"


def test_an_empty_file_adds_nothing(tmp_path):
    path = tmp_path / "empty.yaml"
    path.write_text("", encoding="utf-8")
    assert ParamMerger().merge("brake", [str(path)]) == {}


def test_a_missing_file_is_an_error(tmp_path):
    with pytest.raises(FileNotFoundError):
        ParamMerger().merge("brake", [str(tmp_path / "gone.yaml")])


def test_the_labeler_names_each_origin(tmp_path):
    path = write(tmp_path, "f.yaml", {"brake": {"ros__parameters": {"a": 1}}})
    merged = ParamMerger(lambda p: "label").merge("brake", [path])
    assert merged["a"]["origin"] == "label"
