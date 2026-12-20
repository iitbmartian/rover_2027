"""RunStore: one folder per run, frames named by stamp, rows flushed as they come."""

import csv

import pytest
from rover_bio_control.assay_supervisor.run_store import RunStore

pytestmark = pytest.mark.unit

NOON = 1_765_800_000.0


def rows(store):
    with open(store.folder / "readings.csv", encoding="utf-8", newline="") as file:
        return list(csv.reader(file))


def test_the_folder_is_named_by_run_and_box(tmp_path):
    store = RunStore.open(tmp_path, 2, NOON)
    assert store.folder.parent == tmp_path
    assert store.folder.name.startswith("run_") and store.folder.name.endswith("_box2")
    store.close()


def test_rows_are_on_disk_before_close(tmp_path):
    store = RunStore.open(tmp_path, 3, NOON)
    store.add(NOON + 1.25, b"jpeg", {"t1": 0.5, "t2": float("nan")})
    got = rows(store)
    assert got[0] == ["stamp_iso", "stamp_s", "box", "tube", "value"]
    assert got[1][1:] == ["1765800001.25", "3", "t1", "0.5"]
    assert got[1][0].startswith("2025-12-15T")
    assert got[2][3:] == ["t2", "nan"]
    store.close()


def test_frames_are_named_by_stamp_and_sort_in_time(tmp_path):
    store = RunStore.open(tmp_path, 1, NOON)
    store.add(9.5, b"early", {})
    store.add(NOON, b"late", {})
    names = sorted(p.name for p in (store.folder / "frames").iterdir())
    assert [(store.folder / "frames" / n).read_bytes() for n in names] == [b"early", b"late"]
    store.close()


def test_two_samples_with_the_same_stamp_keep_both_frames(tmp_path):
    store = RunStore.open(tmp_path, 1, NOON)
    store.add(NOON, b"one", {"t1": 1.0})
    store.add(NOON, b"two", {"t1": 2.0})
    frames = sorted((store.folder / "frames").iterdir())
    assert sorted(p.read_bytes() for p in frames) == [b"one", b"two"]
    store.close()


def test_a_frame_without_an_estimate_has_no_row(tmp_path):
    store = RunStore.open(tmp_path, 1, NOON)
    store.add_frame_only(NOON, b"bad")
    assert len(rows(store)) == 1
    assert [p.read_bytes() for p in (store.folder / "frames").iterdir()] == [b"bad"]
    store.close()


def test_the_plot_is_saved_and_close_twice_is_harmless(tmp_path):
    store = RunStore.open(tmp_path, 1, NOON)
    store.save_plot(b"png")
    store.close()
    store.close()
    assert (store.folder / "plot.png").read_bytes() == b"png"
