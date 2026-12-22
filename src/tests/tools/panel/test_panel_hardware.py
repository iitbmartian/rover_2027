"""The Hardware screen on the test pilot with a FakeHub, and its plain classes on their own."""

import asyncio
from dataclasses import replace

import pytest
from rich.text import Text
from textual.widgets import Static, Tabs

from panel.app import PanelApp
from panel.data.hardware_data import (
    BoardFlags,
    BusRow,
    DoctorLines,
    DoctorView,
    DriveVerdict,
    HardwareBook,
    JointRow,
)
from panel.data.hardware_tool import CanTool
from panel.data.hub import FakeHub
from panel.screens.hardware import HardwareScreen
from panel.widgets.graph import BatteryPlots, TracePlot
from panel.widgets.hardware_boards import BoardTable
from panel.widgets.hardware_words import (
    BoardWords,
    BusWords,
    ComputerWords,
    DoctorWords,
    JointWords,
    PowerWords,
)
from panel.widgets.modals import Confirm, EventsLog
from panel.widgets.words import TopBarText

pytestmark = pytest.mark.unit


def run(check, size=(100, 30), prepare=None):
    """Open the panel on the Hardware screen of a FakeHub, then check()."""
    hub = FakeHub()
    if prepare:
        prepare(hub)

    async def go():
        app = PanelApp(hub)
        async with app.run_test(size=size) as pilot:
            await pilot.pause(0.2)
            await pilot.press("f4")
            await pilot.pause(0.3)
            await check(app, pilot, hub)

    asyncio.run(go())
    return hub


def shown(app, name):
    """The words and the colours a Static of the screen shows."""
    plain, spans = app.query_one(HardwareScreen)._shown[name]
    return plain, " ".join(str(s.style) for s in spans)


# -- plain classes -----------------------------------------------------------------------------
class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def book_with_boards(clock, state=1, hashes=None):
    book = HardwareBook(clock, {"can0": 500000}, hashes or {"fl": 7})
    book.bus("can0", "ok", True, 0.2, (1, 2, 3), [("fl", state, 0.1), ("fr", 3, -1.0)])
    return book


def test_book_gives_buses_and_boards_with_their_bit_rate_and_counters():
    view = book_with_boards(Clock()).view()
    bus = view.buses[0]
    assert (bus.name, bus.state, bus.bitrate, bus.errors, bus.send_failed, bus.dropped) == (
        "can0",
        "ok",
        500000,
        1,
        2,
        3,
    )
    assert bus.boards == ("fl", "fr")
    assert [(b.name, b.state) for b in view.boards] == [("fl", "healthy"), ("fr", "lost")]
    assert view.boards[1].age is None  # -1: no frame yet


def test_book_judges_the_config_hash_and_names_the_status_bits():
    clock = Clock()
    book = book_with_boards(clock)
    book.beat("fl", True, "", 0.05, 7, ["steer_cut"], 1)
    row = book.view().boards[0]
    assert row.hash_ok is True and row.age == 0.05
    assert row.bits == ("steer_cut", "restarted")
    book.beat("fl", True, "", 0.05, 8, [], 0)
    assert book.view().boards[0].hash_ok is False
    book.beat("fl", True, "", 0.05, -1, [], 0)  # the board reports none
    assert book.view().boards[0].hash_ok is None


def test_a_board_that_sends_but_refuses_commands_is_unhealthy():
    book = book_with_boards(Clock())
    book.beat("fl", False, "calibrating", 0.05, 7, [], 0)
    row = book.view().boards[0]
    assert (row.state, row.reason) == ("unhealthy", "calibrating")


def test_values_go_stale_after_the_dashboards_times():
    clock = Clock()
    book = book_with_boards(clock)
    book.power_box(30.0, 40.0)
    book.computer("pi", 50.0, 0.3, False, False, False)
    fresh = book.view(("pi",))
    assert not any((fresh.buses[0].stale, fresh.power_box.stale))
    assert not fresh.computers[0].stale
    clock.now += 3.5  # past the bus time (3 s), not past the health time (4 s)
    view = book.view(("pi", "nuc"))
    assert view.buses[0].stale and view.buses[0].state == "not heard"
    assert all(b.stale and b.state == "unknown" for b in view.boards)
    assert not view.power_box.stale and not view.computers[0].stale
    clock.now += 1.0
    view = book.view(("pi", "nuc"))
    assert view.power_box.stale and view.computers[0].stale
    assert not view.computers[1].known  # nuc was never heard


def test_sensors_and_doctor_lines_have_words():
    nan = float("nan")
    assert BoardFlags.sensors([(5.0, 2048.0, 0.1), (7.0, nan, nan)]) == "enc 1 2  mag 1  imu 1"
    assert BoardFlags.sensors([(nan, nan, nan), (nan, nan, nan)]) == ""
    assert [DoctorLines.level(x) for x in ("PASS a", "  WARN b", "FAIL c", "  fix: d")] == [
        "PASS",
        "WARN",
        "FAIL",
        "",
    ]


def test_words_grey_what_is_stale():
    stale = BusRow("can0", "not heard", 500000, stale=True)
    assert "grey50" in str(BusWords.lines((stale,)).spans)
    assert "green" not in str(BusWords.lines((stale,)).spans)
    row = FakeHub().snapshot().hardware.boards[0]
    assert "green" in str(BoardWords.cells(row)[2].style)
    grey = type(row)(row.name, row.bus, "unknown", stale=True)
    assert "grey50" in str(BoardWords.cells(grey)[2].style)


def test_words_colour_warnings_of_computers():
    pi, jetson, _ = FakeHub().snapshot().hardware.computers
    assert "yellow" in str(ComputerWords.line(pi).spans)  # was under-voltage
    assert "yellow" in str(ComputerWords.line(jetson).spans)  # throttled


def test_power_words_give_temperature_and_humidity_or_say_none_came():
    book = HardwareBook(Clock())
    assert PowerWords.lines(book.view().power_box).plain == "no power box readings"
    book.power_box(30.0, 40.0)
    assert PowerWords.lines(book.view().power_box).plain == "30.0 °C  40 %RH"


def test_doctor_words_colour_the_verdicts_and_cut_to_the_room():
    doctor = DoctorView(("PASS a", "WARN b", "FAIL c", "d", "e"))
    text = DoctorWords.lines(doctor, 10)
    assert [str(s.style) for s in text.spans][:3] == ["green", "yellow", "bold red"]
    cut = DoctorWords.lines(doctor, 3).plain.splitlines()
    assert len(cut) == 3 and cut[-1].startswith("...")


def test_can_tool_runs_rover_can_and_reports_failures(tmp_path):
    seen = []

    def run_ok(words):
        seen.append(words[1:])
        return 0, ["fl started"]

    assert CanTool(tmp_path, run_ok).board("start", "fl") == ["fl started"]
    assert seen == [["can", "start", "fl"]]
    CanTool(tmp_path, run_ok).doctor()
    assert seen[-1] == ["can", "doctor"]
    with pytest.raises(ValueError, match="boom"):
        CanTool(tmp_path, lambda words: (1, ["x", "boom"])).board("stop", "fl")
    with pytest.raises(ValueError):
        CanTool(tmp_path, run_ok).board("delete", "fl")
    assert CanTool(tmp_path, lambda words: (1, ["FAIL x"])).doctor() == ["FAIL x"]


# -- the screen --------------------------------------------------------------------------------
def test_buses_and_boards_show():
    async def check(app, pilot, hub):
        table = app.query_one(BoardTable)
        assert [b.name for b in table.rows_now] == [
            "fl", "fr", "bl", "br", "shoulder", "elbow", "wrist", "base",
        ]  # fmt: skip
        assert table.row_count == 8 and table.selected == "fl"
        words, _ = shown(app, "hw-buses")
        assert "can0" in words and "error passive" in words and "500 kbit/s" in words
        assert "can1" in words and "shoulder" in words
        assert "DIFF" in "".join(c.plain for c in BoardWords.cells(table.rows_now[-1]))
        assert "24.6 V" in str(app.query_one("#battery-volts-key", Static).render())
        assert "°C" in shown(app, "hw-power")[0] and "%RH" in shown(app, "hw-power")[0]
        assert "jetson" in shown(app, "hw-computers")[0]

    run(check)


def test_stale_values_are_grey():
    async def check(app, pilot, hub):
        for name in ("hw-buses", "hw-power", "hw-computers"):
            words, styles = shown(app, name)
            assert "grey50" in styles, name
        assert "UV was" in shown(app, "hw-computers")[0]
        assert "bold yellow" not in shown(app, "hw-computers")[1]

    run(check, prepare=lambda hub: hub.hardware.stale.update(
        {"can0", "can1", "power", "computers"}
    ))  # fmt: skip


@pytest.mark.parametrize("key,verb", [("g", "start"), ("k", "stop"), ("e", "restart")])
@pytest.mark.parametrize("capital", [False, True])
def test_board_keys_ask_first_then_call_the_hub(key, verb, capital):
    async def check(app, pilot, hub):
        await pilot.press("down")  # fr
        await pilot.pause(0.1)
        await pilot.press(key.upper() if capital else key)
        await pilot.pause(0.1)
        assert isinstance(app.screen, Confirm)
        assert hub.calls == []  # asked, not done
        await pilot.press("y")
        await pilot.pause(0.1)
        assert ("board", verb, "fr") in hub.calls

    run(check)


def test_no_answer_does_nothing():
    async def check(app, pilot, hub):
        await pilot.press("K")
        await pilot.pause(0.1)
        await pilot.press("n")
        await pilot.pause(0.1)
        assert not any(c[0] == "board" for c in hub.calls)
        assert not isinstance(app.screen, Confirm)

    run(check)


@pytest.mark.parametrize("key", ["d", "D"])
def test_doctor_shows_its_lines(key):
    async def check(app, pilot, hub):
        assert "D runs" in shown(app, "hw-doctor")[0]
        await pilot.press(key)
        await pilot.pause(0.4)
        assert ("doctor",) in hub.calls
        words, styles = shown(app, "hw-doctor")
        assert "PASS" in words and "FAIL" in words and "WARN" in words
        assert "green" in styles and "bold red" in styles

    run(check)


def test_keys_work_with_the_focus_on_the_tab_bar():
    async def check(app, pilot, hub):
        app.query_one(Tabs).focus()
        await pilot.pause(0.1)
        await pilot.press("G")
        await pilot.pause(0.1)
        assert isinstance(app.screen, Confirm)
        await pilot.press("y")
        await pilot.pause(0.1)
        await pilot.press("d")
        await pilot.pause(0.2)
        assert ("board", "start", "fl") in hub.calls and ("doctor",) in hub.calls

    run(check)


def test_keys_do_nothing_while_a_modal_is_open():
    async def check(app, pilot, hub):
        app.query_one(Tabs).focus()
        await pilot.pause(0.1)
        await pilot.press("e")
        await pilot.pause(0.1)
        assert isinstance(app.screen, Confirm)
        for key in ("g", "K", "d", "D", "f"):
            await pilot.press(key)
            await pilot.pause(0.05)
        assert hub.calls == []
        assert isinstance(app.screen, Confirm)

    run(check)


def test_full_and_bench_set_keys_ask_on_this_screen_too():
    async def check(app, pilot, hub):
        await pilot.press("F")
        await pilot.pause(0.1)
        assert isinstance(app.screen, Confirm)
        await pilot.press("y")
        await pilot.pause(0.1)
        assert ("set", "full") in hub.calls

    run(check)


def test_fake_boards_follow_stop_and_start():
    async def check(app, pilot, hub):
        hub.board_action("stop", "bl")
        await pilot.pause(0.3)
        row = next(b for b in app.query_one(BoardTable).rows_now if b.name == "bl")
        assert row.state == "stopped"
        hub.board_action("start", "bl")
        await pilot.pause(0.3)
        row = next(b for b in app.query_one(BoardTable).rows_now if b.name == "bl")
        assert row.state == "healthy"

    run(check)


@pytest.mark.parametrize("size", [(100, 30), (140, 40)])
def test_screen_fits_without_scrollbars(size):
    async def check(app, pilot, hub):
        await pilot.press("d")
        await pilot.pause(0.4)
        screen = app.query_one(HardwareScreen)
        width, height = size
        for widget in screen.query("*"):
            if widget.display and widget.region.height:
                assert widget.region.right <= width, widget
                assert widget.region.bottom <= height, widget
        for widget in [screen, *screen.query("*")]:
            assert not widget.show_vertical_scrollbar, widget
            assert not widget.show_horizontal_scrollbar, widget
        table = app.query_one(BoardTable)
        assert table.region.height >= 9  # the header and the eight boards
        assert len(screen.query(BatteryPlots)) == 1

    run(check, size=size)


@pytest.mark.parametrize("size", [(100, 30), (140, 40)])
def test_overview_shows_every_arm_board_with_its_values_and_graph(size):
    async def check(app, pilot, hub):
        await pilot.press("f1")
        await pilot.pause(0.3)
        said = {
            name: str(app.query_one(f"#arm-words-{name}").render())
            for name in ("shoulder", "elbow", "base", "wrist", "gripper")
        }
        assert "closed loop" in said["shoulder"] and "rad/s" in said["shoulder"]
        assert "at rest" in said["elbow"] and "ends free" in said["base"]
        assert "M1" in said["wrist"] and "M2" in said["wrist"]
        assert "not heard" in said["gripper"]
        for name in ("arm-plot-wrist", "plot-fl", "battery-amps-plot", "command"):
            part = app.query_one(f"#{name}")
            assert part.size.height >= 1 and app.screen.region.contains_region(part.region)

    run(check, size=size)


def test_the_top_bar_has_no_heart():
    async def check(app, pilot, hub):
        assert "♥" not in TopBarText.line(hub.snapshot()).plain

    run(check)


def test_overview_has_a_colour_key_for_wheels_and_two_battery_graphs():
    async def check(app, pilot, hub):
        await pilot.press("f1")
        await pilot.pause(0.3)
        box = app.query_one("#wheel-fl")
        assert Text.from_markup(box.border_subtitle).plain == "angle  speed  target"
        plots = app.query_one("#battery-plot", BatteryPlots)
        assert len(plots.query("TracePlot")) == 2
        key = str(app.query_one("#battery-volts-key", Static).render())
        assert "V" in key and " to " in key  # its value and its range

    run(check)


# -- the verdicts of rover_health ----------------------------------------------------------------
def test_book_gives_the_worst_verdict_and_every_domain():
    book = HardwareBook(Clock())
    assert book.view().health.level == ""
    book.verdict("computers", "warn", "pi: hot")
    book.verdict("mobility", "error", "fl: no reply")
    health = book.view().health
    assert (health.level, health.reason, health.stale) == ("error", "mobility: fl: no reply", False)
    assert [(r.name, r.level) for r in health.rows] == [
        ("computers", "warn"),
        ("mobility", "error"),
    ]


def test_a_silent_required_verdict_is_not_an_ok():
    clock = Clock()
    book = HardwareBook(clock)
    book.verdict("mobility", "ok", "ok")
    health = book.view().health
    assert (health.level, health.reason) == ("stale", "computers: not running")
    book.verdict("computers", "ok", "ok")
    assert (book.view().health.level, book.view().health.reason) == ("ok", "ok")
    clock.now += 5
    book.verdict("mobility", "ok", "ok")  # the computers went silent
    health = book.view().health
    assert (health.level, health.reason) == ("stale", "computers: no longer heard")
    assert not health.stale


def test_the_drive_stack_may_be_down_without_a_word():
    clock = Clock()
    book = HardwareBook(clock)
    book.verdict("mobility", "warn", "fl slow")
    clock.now += 5
    book.verdict("computers", "ok", "ok")
    health = book.view().health
    assert health.level == "ok" and health.rows[-1].reason == "no longer heard"
    clock.now += 5
    assert book.view().health.stale


def test_the_drive_verdict_follows_the_state_of_the_wheel_loops():
    assert DriveVerdict.of(0, "") == ("stale", "ok")
    assert DriveVerdict.of(1, "") == ("ok", "ok")
    assert DriveVerdict.of(1, "fl_drive: no speed, feed forward only")[0] == "warn"
    assert DriveVerdict.of(3, "brake engaged, wheels held still")[0] == "ok"
    assert DriveVerdict.of(4, "setpoints stopped arriving, wheels held still")[0] == "warn"
    assert DriveVerdict.of(5, "no_joint_states") == ("error", "no_joint_states")
    assert DriveVerdict.of(9, "")[0] == "stale"


def test_the_drive_verdict_reaches_the_health_view_as_its_own_row():
    book = HardwareBook(Clock())
    book.verdict("computers", "ok", "ok")
    book.verdict("drive", *DriveVerdict.of(5, "no_joint_states"))
    health = book.view().health
    assert health.level == "error" and "drive: no_joint_states" in health.reason


def test_boards_show_before_their_bus_is_heard():
    book = HardwareBook(Clock(), {"can1": 500000}, expected={"can1": ["wrist", "base"]})
    view = book.view()
    assert [(b.name, b.state, b.stale) for b in view.buses] == [("can1", "not heard", True)]
    assert [(b.name, b.state) for b in view.boards] == [("wrist", "unknown"), ("base", "unknown")]


def test_bus_says_a_lost_driver_and_ids_of_no_board():
    lost = BusRow("can0", "ok", driver=False)
    assert "driver lost" in BusWords.lines([lost]).plain
    assert "unknown 0x0A2" in BusWords.lines([BusRow("can1", "ok", strangers=(0xA2,))]).plain


def test_health_shows_every_domain_with_its_reason():
    async def check(app, pilot, hub):
        plain, colours = shown(app, "hw-health")
        for word in ("rover", "computers", "mobility", "throttles"):
            assert word in plain
        assert "yellow" in colours and "grey50" in colours  # computers warn, mobility is down

    run(check)


def test_low_terminal_shares_one_box_between_health_and_doctor():
    async def check(app, pilot, hub):
        health, doctor = app.query_one("#hw-health-box"), app.query_one("#hw-doctor-box")
        assert health.display and not doctor.display
        await pilot.press("D")
        await pilot.pause(0.2)
        assert doctor.display and not health.display
        await pilot.press("H")
        await pilot.pause(0.2)
        assert health.display and not doctor.display

    run(check)


def test_high_terminal_shows_health_and_doctor():
    async def check(app, pilot, hub):
        assert app.query_one("#hw-health-box").display
        assert app.query_one("#hw-doctor-box").display

    run(check, size=(140, 40))


def test_capital_answers_a_question():
    async def check(app, pilot, hub):
        await pilot.press("g", "N")
        await pilot.pause(0.1)
        assert hub.calls == []
        await pilot.press("g", "Y")
        await pilot.pause(0.1)
        assert hub.calls == [("board", "start", "fl")]

    run(check)


def test_a_board_shows_its_own_heartbeat_when_no_can_manager_is_heard():
    clock = Clock()
    book = HardwareBook(clock, hashes={"fl": 7}, expected={"can0": ["fl", "fr", "bl"]})
    book.beat("fl", True, "", 0.1, 7, [], -1)
    book.beat("fr", False, "no reply", 2.0, -1, [], -1)
    rows = {b.name: b for b in book.view().boards}
    assert (rows["fl"].state, rows["fl"].hash_ok, rows["fl"].stale) == ("healthy", True, False)
    assert (rows["fr"].state, rows["fr"].reason) == ("unhealthy", "no reply")
    assert rows["bl"].state == "unknown" and rows["bl"].stale
    clock.now += 5
    assert all(b.state == "unknown" for b in book.view().boards)


def test_a_computer_without_a_known_sensor_shows_no_temperature():
    book = HardwareBook(Clock())
    book.computer("pi", float("nan"), 0.5, False, False, False)
    words = ComputerWords.lines(book.view(["pi"]).computers).plain
    assert "nan" not in words and "—" in words


def joint(name, level="warn", reason="not calibrated", angle=None):
    return JointRow(name, level, reason, angle, None, 0.1)


def test_joints_show_what_is_wrong_and_the_wheels_they_hold_back():
    clock = Clock()
    book = HardwareBook(clock)
    assert "start the joints process" in JointWords.lines(book.view().joints).plain
    rows = [
        joint("fl_steer", "error", "magnet missing, not calibrated"),
        joint("fr_steer", angle=1),
    ]
    book.joints("error", "not published: fl_steer magnet_missing", rows)
    joints = book.view().joints
    top, left, right = JointWords.lines(joints).plain.split("\n")
    assert "not published: fl steer magnet missing" in top
    assert "—" in left and "magnet missing, not calibrated" in left and "57.3°" in right
    assert joints.trouble("fl") == "magnet missing"
    assert joints.trouble("fr") == "waits for fl steer"
    clock.now += 10
    stale = book.view().joints
    assert stale.trouble("fl") == "" and "no longer heard" in JointWords.lines(stale).plain


def test_the_overview_names_why_a_wheel_has_no_data():
    async def check(app, pilot, hub):
        await pilot.press("f1")
        await pilot.pause(0.05)
        box = app.screen_now.query_one("#wheel-fl")
        wheel = next(w for w in hub.snapshot().wheels if w.name == "fl")
        box.update_from(replace(wheel, fresh=False), False, "magnet missing")
        assert box.border_title == "fl front left: magnet missing"
        box.update_from(replace(wheel, fresh=True), False, "magnet missing")
        assert box.border_title == "fl front left"

    run(check)


@pytest.mark.parametrize("size", [(100, 30), (160, 50)])
def test_ctrl_l_shows_the_events_on_any_screen_and_closes(size):
    async def check(app, pilot, hub):
        hub.events.add("♪ board lost: fl", "warn")
        await pilot.pause(0.2)
        await pilot.press("ctrl+l")
        await pilot.pause(0.2)
        assert isinstance(app.screen, EventsLog)
        assert "♪ board lost: fl" in str(app.screen.query_one(Static).render())
        await pilot.press("escape")
        await pilot.pause(0.1)
        assert not isinstance(app.screen, EventsLog)

    run(check, size)


@pytest.mark.parametrize(
    "values",
    [
        (-1.2490275407519657e-308, -1.0408562839599716e-308),  # a board sending near-zero noise
        (float("inf"), 1.0),
        (float("nan"), 1.0),
        (float("-inf"), float("nan")),
    ],
)
def test_a_graph_draws_values_that_plotext_cannot_scale(values):
    import plotext

    ages, shown = TracePlot.drawable(range(len(values)), values)
    assert all(abs(value) == 0.0 or abs(value) > 1e-9 for value in shown)
    plotext.clear_figure()
    plotext.plot_size(40, 10)
    if shown:
        plotext.plot([-age for age in ages], shown, marker="braille")
    plotext.build()
