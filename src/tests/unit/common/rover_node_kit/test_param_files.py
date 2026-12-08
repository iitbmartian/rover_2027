"""Parameter files a user hands to a launch file: old node blocks and unknown settings are named."""

import pytest
import yaml
from rover_node_kit.launch.settings_files import RENAMED_NODES, SettingsFiles

pytestmark = pytest.mark.unit


def written(path, content):
    path.write_text(yaml.safe_dump(content))
    return str(path)


@pytest.mark.parametrize("block", [*RENAMED_NODES, "/odrive"])
def test_a_block_of_a_node_that_is_gone_is_refused_with_its_new_names(tmp_path, block):
    path = written(tmp_path / "old.yaml", {block: {"ros__parameters": {"x": 1}}})
    with pytest.raises(RuntimeError) as error:
        SettingsFiles.refuse_renamed_nodes(["", path])
    assert all(name in str(error.value) for name in RENAMED_NODES[block.lstrip("/")])


def test_files_of_the_new_nodes_and_empty_files_pass(tmp_path):
    new = written(tmp_path / "new.yaml", {n: {} for pair in RENAMED_NODES.values() for n in pair})
    empty = written(tmp_path / "empty.yaml", None)
    SettingsFiles.refuse_renamed_nodes([new, empty, ""])


SHIPPED = {"a": {"ros__parameters": {"fl": {"invert": False}, "swap": False}}}


def test_a_part_of_the_shipped_settings_passes(tmp_path):
    known = written(tmp_path / "shipped.yaml", SHIPPED)
    part = written(tmp_path / "part.yaml", {"a": {"ros__parameters": {"fl": {"invert": True}}}})
    SettingsFiles.refuse_unknown_settings(part, known)


@pytest.mark.parametrize(
    "content,word",
    [
        ({"b": {"ros__parameters": {"swap": True}}}, "node b"),
        ({"a": {"ros__parameters": {"fx": {"invert": True}}}}, "a: fx.invert"),
        ({"a": {"ros__parameters": {"fl": {"invrt": True}}}}, "a: fl.invrt"),
        ({"a": {"ros__parameter": {"swap": True}}}, "ros__parameter.swap"),
    ],
)
def test_an_unknown_node_or_setting_is_refused_by_name(tmp_path, content, word):
    known = written(tmp_path / "shipped.yaml", SHIPPED)
    with pytest.raises(RuntimeError, match=word):
        SettingsFiles.refuse_unknown_settings(written(tmp_path / "user.yaml", content), known)
