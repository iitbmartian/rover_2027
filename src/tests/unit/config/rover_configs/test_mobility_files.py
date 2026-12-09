"""The drive files of configs/mobility exist, hold the block of their node, and agree where two
nodes follow one value. Needs no ROS: the node table is read from settings.py as text."""

import ast
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigFiles  # noqa: E402

pytestmark = pytest.mark.unit

SETTINGS = REPO / "src/controls/mobility/rover_drive_control/rover_drive_control/settings.py"
FILES = ConfigFiles(share=None)


def tuned_files():
    """TUNED_FILES of settings.py: node name -> path below configs/."""
    for statement in ast.parse(SETTINGS.read_text(encoding="utf-8")).body:
        if isinstance(statement, ast.Assign) and statement.targets[0].id == "TUNED_FILES":
            return ast.literal_eval(statement.value)
    raise AssertionError("settings.py has no TUNED_FILES")


def parameters(relative, node):
    data = yaml.safe_load(FILES.path(relative).read_text(encoding="utf-8"))
    assert list(data) == [node], f"{relative} must hold the block of {node} only"
    return data[node]["ros__parameters"]


def node_parameters(node):
    return parameters(tuned_files()[node], node)


NODES = ["swerve_kinematics", "wheel_controller", "wheel_odometry", "mobility_health"]


@pytest.mark.parametrize("node", NODES)
def test_every_node_file_exists_and_holds_the_block_of_its_node(node):
    relative = tuned_files()[node]
    assert relative.startswith("mobility/nodes/")
    assert node_parameters(node)


def test_the_node_folder_holds_the_files_of_the_table_and_no_other():
    listed = {Path(p).name for p in tuned_files().values()}
    found = {p.name for p in (REPO / "configs/mobility/nodes").glob("*.yaml")}
    assert found == listed


def test_the_keys_two_nodes_repeat_agree():
    steering = node_parameters("swerve_kinematics")
    health = node_parameters("mobility_health")
    for key in ("zero_command", "cmd_vel_stamped"):
        assert health[key] == steering[key], key
    assert health["cmd_vel_timeout"] == steering["command_timeout"]
    feedback = {node: node_parameters(node)["feedback_msg"] for node in tuned_files()}
    assert len(set(feedback.values())) == 1, feedback


def test_the_names_and_the_mux_load():
    names = yaml.safe_load(FILES.path("mobility/names.yaml").read_text(encoding="utf-8"))["names"]
    assert names and all(isinstance(v, str) for v in names.values())
    mux = yaml.safe_load(FILES.path("mobility/mux.yaml").read_text(encoding="utf-8"))
    assert "topics" in mux["twist_mux"]["ros__parameters"]
