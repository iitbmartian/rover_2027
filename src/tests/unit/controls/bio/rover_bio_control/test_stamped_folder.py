"""StampedFolder: one new folder per run, never shared."""

import pytest
from rover_bio_control.storage.stamped_folder import StampedFolder

pytestmark = pytest.mark.unit

NOON = 1_765_800_000.0  # a fixed time, so the names are known


def test_the_folder_is_named_by_its_start_time(tmp_path):
    folder = StampedFolder.create(tmp_path, "run", suffix="_box2", now=NOON)
    assert folder.is_dir()
    assert folder.parent == tmp_path
    assert folder.name.startswith("run_") and folder.name.endswith("_box2")


def test_two_folders_in_the_same_second_never_mix(tmp_path):
    first = StampedFolder.create(tmp_path, "attempt", now=NOON)
    second = StampedFolder.create(tmp_path, "attempt", now=NOON)
    third = StampedFolder.create(tmp_path, "attempt", now=NOON)
    assert len({first, second, third}) == 3
    assert second.name == f"{first.name}__1"
    assert third.name == f"{first.name}__2"


def test_a_missing_root_is_made(tmp_path):
    folder = StampedFolder.create(tmp_path / "a" / "b", "run", now=NOON)
    assert folder.is_dir()
