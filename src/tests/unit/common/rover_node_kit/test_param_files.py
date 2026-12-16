"""Parameter files a user hands to a launch file: blocks of nodes that are gone are named."""

import pytest
import yaml
from rover_node_kit.launch.settings_files import RENAMED_NODES, SettingsFiles

pytestmark = pytest.mark.unit


def written(path, content):
    path.write_text(yaml.safe_dump(content))
    return str(path)


@pytest.mark.parametrize("block", [*RENAMED_NODES, "/shoulder_actuator"])
def test_a_block_of_a_node_that_is_gone_is_refused_with_its_new_names(tmp_path, block):
    path = written(tmp_path / "old.yaml", {block: {"ros__parameters": {"x": 1}}})
    with pytest.raises(RuntimeError) as error:
        SettingsFiles.refuse_renamed_nodes(["", path])
    assert all(name in str(error.value) for name in RENAMED_NODES[block.lstrip("/")])


def test_files_of_the_new_nodes_and_empty_files_pass(tmp_path):
    new = written(tmp_path / "new.yaml", {n: {} for pair in RENAMED_NODES.values() for n in pair})
    empty = written(tmp_path / "empty.yaml", None)
    SettingsFiles.refuse_renamed_nodes([new, empty, ""])
