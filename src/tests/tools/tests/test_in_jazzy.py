"""The dependency image is rebuilt when the rover command changes."""

import sys
from pathlib import Path

import pytest
from tree import write

pytestmark = pytest.mark.unit

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "local"))
import in_jazzy  # noqa: E402


@pytest.mark.parametrize(
    "name,changes",
    [("tools/rover", True), ("deps/a.repos", True), ("src/tests/tools/run/gate.py", False)],
)
def test_what_changes_the_image(tmp_path, monkeypatch, name, changes):
    write(tmp_path, {".github/workflows/ci.yml": "      image: ros:x\n", name: "one"})
    monkeypatch.setattr(in_jazzy, "file_list", lambda repo: [name])
    before = in_jazzy.image_tag(tmp_path)
    write(tmp_path, {name: "two"})
    assert (in_jazzy.image_tag(tmp_path) != before) is changes
