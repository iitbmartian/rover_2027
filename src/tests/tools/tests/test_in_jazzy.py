"""The local dependency image is the CI one, named by the hash of its inputs."""

import sys
from pathlib import Path

import pytest
from tree import write

pytestmark = pytest.mark.unit

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "local"))
import in_jazzy  # noqa: E402


@pytest.mark.parametrize(
    "name,changes",
    [
        ("tools/config.yaml", True),
        ("deps/a.repos", True),
        ("docker/Dockerfile.ci", True),
        ("tools/rover", False),
        ("src/tests/tools/run/gate.py", False),
    ],
)
def test_what_changes_the_image(tmp_path, monkeypatch, name, changes):
    write(tmp_path, {name: "setup: {apt: [one], debs: {}}"})
    monkeypatch.setattr(in_jazzy, "file_list", lambda repo: [name])
    before = in_jazzy.image_tag(tmp_path)
    write(tmp_path, {name: "setup: {apt: [two], debs: {}}"})
    assert (in_jazzy.image_tag(tmp_path) != before) is changes
    assert before.startswith("rover-jazzy:")
