"""The data of the panel: histories, readings, drive keys, events, snapshot. No terminal, no ROS."""

import math
from pathlib import Path

import pytest

from panel.data.battery import BatteryJudge, BatteryLimits
from panel.data.driving import DriveKeys
from panel.data.events import EventLog
from panel.data.hub import FakeHub
from panel.data.readings import Readings, ReadingTimes
from panel.data.recorder import Recorder
from panel.data.series import Series
from panel.data.snapshot import DOWN, UP, Snapshot
from panel.widgets.words import Clock, Spark, TopBarText

pytestmark = pytest.mark.unit
REPO = Path(__file__).resolve().parents[4]


class FakeClock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


def test_a_series_keeps_one_value_per_gap_and_drops_the_old_ones():
    series = Series(span=10.0, gap=1.0)
    for second in range(30):
        series.add(float(second), second)
        series.add(second + 0.5, -1)  # inside the gap: left out
    assert series.values() == tuple(float(s) for s in range(19, 30))
    assert series.ages(29.0)[-1] == 0.0 and series.ages(29.0)[0] == 10.0


def test_the_battery_keeps_five_minutes_and_the_view_says_when_it_is_old():
    clock = FakeClock()
    readings = Readings(clock)
    for _ in range(400):
        clock.now += 1.0
        readings.battery(24.0, 5.0)
    view = readings.battery_view()
    assert view.known and view.volts == pytest.approx(24.0)
    assert len(view.volts_trace.values) == 301  # 5 minutes at one a second
    clock.now += 10.0
    assert not readings.battery_view().known  # an old voltage must not look new


def test_a_wheel_gives_degrees_and_metres_per_second_with_its_target_and_ten_seconds():
    clock = FakeClock()
    readings = Readings(clock, wheel_radius=0.15)
    for _ in range(300):
        clock.now += 0.05
        readings.wheel("fl", math.pi / 2, 2.0, valid=True)
        readings.wheel_target("fl", angle=math.pi / 4, speed=4.0)
    fl = readings.wheel_views()[0]
    assert (fl.name, fl.fresh) == ("fl", True)
    assert fl.angle == pytest.approx(90.0) and fl.speed == pytest.approx(0.3)
    assert fl.angle_target == pytest.approx(45.0) and fl.speed_target == pytest.approx(0.6)
    assert max(fl.speed_trace.ages) <= 10.0 and len(fl.speed_trace.values) <= 101
    clock.now += 2.0
    assert not readings.wheel_views()[0].fresh  # no message for 2 s: not heard
    assert readings.wheel_views()[1].angle is None


def test_a_wheel_that_is_not_valid_shows_no_value():
    readings = Readings(FakeClock())
    readings.wheel("fr", 1.0, 1.0, valid=False)
    assert readings.wheel_views()[1].fresh is False


def test_buses_are_up_down_or_not_heard():
    clock = FakeClock()
    readings = Readings(clock, times=ReadingTimes(bus_stale=3.0))
    readings.bus("can0", True, "ok")
    readings.bus("can1", True, "bus off")
    states = {b.name: b.state for b in readings.bus_views(("can0", "can1", "can2"))}
    assert states == {"can0": "up", "can1": "down", "can2": "unknown"}
    clock.now += 5.0
    assert readings.bus_views(("can0",))[0].state == "unknown"


def test_the_command_view_carries_the_mode_scale_and_keys():
    readings = Readings(FakeClock())
    readings.mode("crab")
    readings.command(0.4, 0.0, 0.1)
    view = readings.command_view(0.5, "keys", ("ackermann", "crab"), ("forward",))
    assert (view.mode, view.vx, view.wz, view.scale, view.held) == (
        "crab",
        0.4,
        0.1,
        0.5,
        ("forward",),
    )


def test_a_key_drives_while_it_repeats_and_lets_go_0_3_seconds_after_the_last_repeat():
    clock, sent = FakeClock(), []
    keys = DriveKeys(sent.append, clock)
    assert keys.press("w") and sent == [["forward"]]
    clock.now += 0.2
    keys.press("w")  # a repeat
    clock.now += 0.2
    keys.tick()
    assert sent[-1] == ["forward"]  # 0.2 s after the last repeat: still driving
    clock.now += 0.15
    keys.tick()
    assert sent[-1] == []  # 0.35 s: stopped
    count = len(sent)
    keys.tick()
    assert len(sent) == count  # and it says so once


def test_two_keys_and_a_key_that_drives_nothing():
    clock, sent = FakeClock(), []
    keys = DriveKeys(sent.append, clock)
    keys.press("w")
    keys.press("a")
    assert sent[-1] == ["forward", "left"]
    assert not keys.press("z")


def test_stop_lets_go_at_once_and_only_when_something_was_sent():
    clock, sent = FakeClock(), []
    keys = DriveKeys(sent.append, clock)
    keys.stop()
    assert sent == []
    keys.press("s")
    keys.stop()
    assert sent[-1] == []


def test_the_events_keep_the_newest_and_count_a_repeated_line_once():
    log = EventLog(kept=3, now=lambda: 0.0)
    for text in ("a", "a", "b", "c", "d"):
        log.add(text)
    assert [e.text for e in log.view()] == ["b", "c", "d"]


def test_the_recorder_runs_the_script_of_this_checkout():
    ran = []

    def run(words):
        ran.append(words)
        return (0, "recording into x") if "record" in words else (1, "")

    recorder = Recorder(Path("/repo"), "tools/pi/rover.sh", run)
    assert recorder.start() == "recording into x"
    assert ran[0][-3:] == ["bash", "/repo/tools/pi/rover.sh", "record"]
    assert recorder.running() is False
    with pytest.raises(ValueError, match="not recording"):
        Recorder(Path("/repo"), "rover.sh", lambda w: (1, "not recording")).stop()


def test_the_fake_hub_gives_a_full_snapshot_and_keeps_the_calls():
    clock = FakeClock()
    hub = FakeHub(clock)
    snap = hub.snapshot()
    assert isinstance(snap, Snapshot) and snap.brake is True
    assert len(snap.wheels) == 4 and len(snap.processes) > 3 and snap.battery.known
    hub.request_brake(False)
    hub.process_down("can")
    assert hub.calls == [("brake", False), ("down", "can")]
    assert hub.snapshot().brake is False
    assert hub.snapshot().processes[0].state == DOWN
    assert UP == "up"


def test_the_top_bar_says_brake_battery_buses_processes_recording_and_clock():
    hub = FakeHub(FakeClock())
    text = TopBarText.line(hub.snapshot()).plain
    assert "BRAKE ON" in text and " V " in text and "rec" in text
    assert "CAN" in text and "●" in text
    hub.request_brake(False)
    hub.set_recording(True)
    text = TopBarText.line(hub.snapshot()).plain
    assert "brake off" in text and "REC 0:00" in text


def test_a_spark_line_and_a_clock():
    assert Spark.line([1, 2, 3, 4], 4) == "▁▃▆█"
    assert Spark.line([], 4) == ""
    assert Clock.text(75) == "1:15" and Clock.text(3725) == "1:02:05"


def test_the_top_bar_says_no_ros_when_there_is_none():
    pytest.importorskip("rich")
    from dataclasses import replace

    from panel.data.hub import FakeHub
    from panel.widgets.words import TopBarText

    snap = FakeHub().snapshot()
    assert "NO ROS" not in TopBarText.line(snap).plain
    assert "NO ROS" in TopBarText.line(replace(snap, problem="no ROS readings: rclpy")).plain


def test_a_low_battery_is_shown_and_stays_low_until_it_is_back_by_the_margin():
    limits = BatteryLimits(22.5, 21.5, 0.3)
    clock = FakeClock()
    readings = Readings(clock, battery=BatteryJudge(limits))
    levels = []
    for volts in (22.5, 22.4, 22.7, 22.8, 21.4, 21.7, 21.8, 23.0):
        clock.now += 1.0
        readings.battery(volts, 1.0)
        levels.append(readings.battery_view().level)
    assert levels == ["ok", "warn", "warn", "ok", "bad", "bad", "warn", "ok"]


def test_a_voltage_that_is_no_number_is_no_reading():
    readings = Readings(FakeClock())
    readings.battery(float("nan"), 1.0)
    assert not readings.battery_view().known and readings.silence() == 0.0


def test_the_limits_of_the_repository_are_in_order():
    limits = BatteryLimits.load(REPO)
    assert 21.0 < limits.error < limits.warn and 0 < limits.margin < limits.warn - limits.error
