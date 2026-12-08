import shutil
from pathlib import Path

import configs_check
import pytest

pytestmark = pytest.mark.unit
REPO = Path(__file__).resolve().parents[4]


def copy_configs(tmp_path):
    shutil.copytree(
        REPO / "configs", tmp_path / "configs", ignore=shutil.ignore_patterns("__pycache__")
    )
    return tmp_path


def test_the_repository_passes():
    assert configs_check.ConfigsCheck(REPO).problems() == []


def test_a_load_error_is_a_problem(tmp_path):
    root = copy_configs(tmp_path)
    (root / "configs" / "boards" / "wrist.yaml").unlink()
    found = configs_check.ConfigsCheck(root).problems()
    assert len(found) == 1 and "wrist.yaml" in found[0]


def test_an_inconsistency_is_a_problem(tmp_path):
    root = copy_configs(tmp_path)
    nodes = root / "configs" / "can" / "nodes.yaml"
    nodes.write_text(nodes.read_text().replace("node_id: 2,", "node_id: 1,"))
    assert any("node_id 1" in p for p in configs_check.ConfigsCheck(root).problems())
