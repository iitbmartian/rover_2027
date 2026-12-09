"""FlightRecorder and SnapshotTrigger: the last frames on disk when something goes wrong."""

import json

import pytest
from rover_can_supervisor.collectors.recorder import FlightRecorder
from rover_can_supervisor.collectors.snapshot_trigger import SnapshotTrigger
from rover_can_supervisor.status.readings import Row

pytestmark = pytest.mark.unit


def recorder(tmp_path, frames=3, window=10.0, keep=2):
    return FlightRecorder(["fr", "fl"], frames, window, tmp_path / "snapshots", keep)


def lines(folder):
    return [json.loads(line) for line in (folder / "frames.jsonl").read_text().splitlines()]


def test_a_snapshot_holds_the_newest_frames_of_every_board(tmp_path):
    r = recorder(tmp_path)
    for i in range(5):
        r.take("fr", "rx", float(i), 4, bytes([i] * 8))
    r.take("fl", "tx", 5.0, 9, bytes(5))
    folder = r.snapshot("board fr lost", "2026-12-09_10-00-00", 6.0, "report text")
    found = lines(folder)
    assert [(f["board"], f["dir"], f["type"], f["data"]) for f in found] == [
        ("fr", "rx", 4, "0202020202020202"),
        ("fr", "rx", 4, "0303030303030303"),
        ("fr", "rx", 4, "0404040404040404"),
        ("fl", "tx", 9, "0000000000"),
    ]
    assert [f["t"] for f in found[:3]] == [2.0, 3.0, 4.0]


def test_frames_older_than_the_window_are_left_out(tmp_path):
    r = recorder(tmp_path, window=2.0)
    r.take("fr", "rx", 1.0, 4, bytes(8))
    r.take("fr", "rx", 9.0, 4, bytes(8))
    assert [f["t"] for f in lines(r.snapshot("x", "s1", 10.0, ""))] == [9.0]


def test_the_report_is_written_beside_the_frames(tmp_path):
    folder = recorder(tmp_path).snapshot(
        "bus off", "2026-12-09_10-00-00", 1.0, "bus: off\nboards: ok"
    )
    assert (folder / "report.txt").read_text() == "reason: bus off\nbus: off\nboards: ok\n"
    assert folder.name == "2026-12-09_10-00-00_bus_off"


def test_only_the_newest_snapshots_are_kept(tmp_path):
    r = recorder(tmp_path, keep=2)
    for stamp in ("a1", "a2", "a3"):
        r.snapshot("x", stamp, 1.0, "")
    assert sorted(p.name for p in (tmp_path / "snapshots").iterdir()) == ["a2_x", "a3_x"]


def test_an_unknown_board_is_ignored(tmp_path):
    r = recorder(tmp_path)
    r.take("nobody", "rx", 0.0, 4, bytes(8))
    assert lines(r.snapshot("x", "s", 1.0, "")) == []


def row(name, level, message="", **values):
    return Row(f"can_supervisor: {name}", level, message, values)


def test_a_board_that_gets_lost_triggers_once():
    trigger = SnapshotTrigger("can_supervisor", holdoff=5.0)
    ok = [row("board fr", "ok", "healthy"), row("bus can0", "ok", "ok", driver="active")]
    bad = [
        row(
            "board fr",
            "error",
            "lost: no frame",
        ),
        row("bus can0", "ok", "ok", driver="active"),
    ]
    assert trigger.check(ok, 0.0) is None
    assert trigger.check(bad, 1.0) == "board fr lost"
    assert trigger.check(bad, 2.0) is None


def test_a_driver_that_is_not_active_triggers():
    trigger = SnapshotTrigger("can_supervisor", holdoff=5.0)
    trigger.check([row("bus can1", "ok", "ok", driver="active")], 0.0)
    found = trigger.check([row("bus can1", "warn", "driver inactive", driver="inactive")], 1.0)
    assert found == "bus can1 driver inactive"


@pytest.mark.parametrize("state", ["waiting", "unconfigured", "inactive"])
def test_bring_up_never_triggers_a_snapshot(state):
    trigger = SnapshotTrigger("can_supervisor", holdoff=0.0)
    coming_up = [
        row("bus can0", "warn", f"driver {state}", driver=state, keeper="bringing up"),
        row("bus can1", "warn", f"driver {state}", driver=state, keeper="bringing up"),
    ]
    assert trigger.check(coming_up, 0.0) is None
    assert trigger.check(coming_up, 1.0) is None


def test_a_driver_that_does_not_come_up_triggers_once_the_keeper_gave_up():
    trigger = SnapshotTrigger("can_supervisor", holdoff=0.0)
    waiting = [row("bus can0", "warn", "x", driver="unconfigured", keeper="bringing up")]
    assert trigger.check(waiting, 0.0) is None
    gave_up = [row("bus can0", "warn", "x", driver="unconfigured", keeper="gave up after 5 tries")]
    assert trigger.check(gave_up, 1.0) == "bus can0 driver unconfigured"


def test_a_board_lost_while_the_drivers_come_up_still_triggers():
    trigger = SnapshotTrigger("can_supervisor", holdoff=0.0)
    rows = [
        row("bus can0", "warn", "driver waiting", driver="waiting", keeper="bringing up"),
        row("board fr", "error", "lost: no frame"),
    ]
    assert trigger.check(rows, 0.0) == "board fr lost"


def test_bus_off_and_under_voltage_trigger():
    trigger = SnapshotTrigger("can_supervisor", holdoff=0.0)
    assert (
        trigger.check([row("bus can0", "error", "bus off", driver="active")], 0.0)
        == "bus can0 bus off"
    )
    found = trigger.check([row("system", "error", "under-voltage now")], 1.0)
    assert found == "system under-voltage now"


def test_the_holdoff_delays_the_next_snapshot_and_keeps_the_cause():
    trigger = SnapshotTrigger("can_supervisor", holdoff=10.0)
    trigger.check([row("board fr", "ok", "healthy")], 0.0)
    assert trigger.check([row("board fr", "error", "lost: x")], 1.0) == "board fr lost"
    both = [row("board fr", "error", "lost: x"), row("board fl", "error", "unhealthy: y")]
    assert trigger.check(both, 2.0) is None
    assert trigger.check(both, 12.0) == "board fl unhealthy"


def test_the_overall_row_never_triggers():
    trigger = SnapshotTrigger("can_supervisor", holdoff=0.0)
    assert trigger.check([row("overall", "error", "can0: board fr lost for 3 s")], 0.0) is None


def test_a_cleared_problem_can_trigger_again():
    trigger = SnapshotTrigger("can_supervisor", holdoff=0.0)
    bad = [row("board fr", "error", "lost: x")]
    assert trigger.check(bad, 0.0) == "board fr lost"
    assert trigger.check([row("board fr", "ok", "healthy")], 1.0) is None
    assert trigger.check(bad, 2.0) == "board fr lost"
