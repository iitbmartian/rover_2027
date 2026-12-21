"""The Bench screen on Textual's test pilot, with a FakeHub whose bench is BenchSession."""

import asyncio
import threading
import time
from types import SimpleNamespace

import pytest
from textual.widgets import Button, Input, Label, Static

from panel.app import PanelApp
from panel.data.bench_data import BenchControl, BenchFiles, BenchForm, BenchView
from panel.data.events import EventLog
from panel.data.hub import FakeHub
from panel.screens.bench import BenchScreen

pytestmark = pytest.mark.unit


class FakeClock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def run(check, size=(100, 30)):
    """Open the panel on the Bench screen; `await check(app, pilot, hub, clock)`."""
    clock = FakeClock()
    hub = FakeHub(clock)

    async def go():
        app = PanelApp(hub, clock=clock)
        async with app.run_test(size=size) as pilot:
            await pilot.pause(0.2)
            await pilot.press("f3")
            await pilot.pause(0.3)
            await check(app, pilot, hub, clock)

    asyncio.run(go())
    return hub


def running(hub, wheel="fl"):
    return hub.bench_poll("duty").board(wheel).active


async def type_into(app, pilot, field, text):
    app.screen_now.query_one(f"#{field}", Input).value = text
    await pilot.pause(0.05)  # the box takes the value before the next click


def reason(app):
    return app.screen_now.query_one("#bench-reason", Static).render().plain


def test_the_inputs_reach_the_hub_with_their_numbers():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await type_into(app, pilot, "f-first", "0.1")
        await type_into(app, pilot, "f-second", "0.3")
        await type_into(app, pilot, "f-secs", "1.5")
        await pilot.click("#b-all")
        await pilot.click("#bench-board-br")  # its own boxes, with their start values
        await pilot.click("#b-first")
        calls = [c for c in hub.calls if c[0] == "bench_run"]
        assert calls[0] == ("bench_run", "fl", {"M1": 0.1, "M2": 0.3}, 1.5)
        assert running(hub, "fl") and running(hub, "br")
        await pilot.click("#b-second")
        assert calls[1] == ("bench_run", "br", {"M1": 0.2}, 2.0)
        assert hub.calls[-1] == ("bench_run", "br", {"M2": 0.2}, 2.0)

    run(check)


def test_the_angle_and_speed_mode_sends_both_numbers():
    async def check(app, pilot, hub, clock):
        hub.process_up("loops")
        await pilot.press("m")
        await pilot.pause(0.2)
        await type_into(app, pilot, "f-first", "-20")
        await type_into(app, pilot, "f-second", "1.5")
        await pilot.click("#b-all")
        assert ("bench_run", "fl", {"angle": -20.0, "speed": 1.5}, None) in hub.calls
        clock.now += 0.05  # the next send is due
        await pilot.pause(0.3)
        assert hub.bench.setpoints  # the node got it
        await pilot.click("#b-stop")
        assert hub.calls[-1] == ("bench_stop", "fl")

    run(check)


def test_loops_need_the_process_and_u_starts_it():
    async def check(app, pilot, hub, clock):
        await pilot.click("#bench-mode-loops")
        await pilot.pause(0.2)
        assert "press U" in reason(app)
        await pilot.press("U")
        assert ("up", "loops") in hub.calls
        await pilot.pause(0.3)
        assert "press U" not in reason(app)

    run(check)


def test_a_refused_value_shows_the_reason():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await type_into(app, pilot, "f-first", "0.5")
        await pilot.click("#b-first")
        assert "at most 0.4 duty" in reason(app)
        await type_into(app, pilot, "f-first", "abc")
        await pilot.click("#b-first")
        assert "'abc' is not a number" in reason(app)
        await type_into(app, pilot, "f-first", "0.2")
        await pilot.click("#b-first")
        await pilot.pause(0.2)
        assert "at most" not in reason(app) and running(hub)
        hub.request_brake(True)
        await pilot.click("#b-first")
        assert reason(app) == "the brake is engaged"

    run(check)


@pytest.mark.parametrize("key", ["space", "escape"])
def test_space_and_escape_stop_every_wheel_also_inside_an_input(key):
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-first")
        await pilot.click("#bench-board-fr")
        await pilot.click("#b-first")
        assert running(hub, "fl") and running(hub, "fr")
        app.screen_now.query_one("#f-first", Input).focus()
        await pilot.pause(0.05)
        await pilot.press(key)
        assert hub.calls[-1] == ("bench_stop", None)
        assert not running(hub, "fl") and not running(hub, "fr")
        assert app.screen_now.query_one("#f-first", Input).value == "0.2"  # no space typed

    run(check)


def test_stop_all_button_and_stop_wheel():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-first")
        await pilot.press("p")
        assert hub.calls[-1] == ("bench_stop", "fl") and not running(hub)
        await pilot.click("#b-first")
        await pilot.click("#bench-stop-all")
        assert hub.calls[-1] == ("bench_stop", None) and not running(hub)

    run(check)


def test_leaving_the_screen_stops_the_wheels():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-first")
        assert running(hub)
        await pilot.press("f1")
        await pilot.pause(0.1)
        assert ("bench_leave",) in hub.calls
        assert not running(hub)

    run(check)


def test_the_deadman_stops_the_wheels_when_the_polls_stop():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-first")
        clock.now += 1.5  # nobody polls
        hub.bench.tick()
        assert not hub.bench.session._runs.running("fl")
        assert hub.bench.sent[-1] == {}  # nothing runs any more

    run(check)


@pytest.mark.parametrize("name", ["full", "bench", "stop"])
def test_a_set_stops_the_bench_first(name):
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-first")
        assert running(hub)
        hub.run_set(name)
        assert not hub.bench.session._runs.running("fl")

    run(check)


@pytest.mark.parametrize("name", ["full", "bench", "stop"])
def test_the_rover_hub_stops_the_bench_before_a_set(name):
    pytest.importorskip("yaml")
    try:
        from panel.data.rover_hub import RoverHub
    except ImportError as error:  # tools/commands or app are not on the path here
        pytest.skip(str(error))
    order = []
    hub = object.__new__(RoverHub)
    hub._simulator, hub._domain = "", "no dashboard here"
    hub._ros = SimpleNamespace(bench=SimpleNamespace(shut=lambda: order.append("shut")))
    hub._settings = SimpleNamespace(sets={"full": [], "bench": []})
    hub._processes_action = lambda *args: order.append("set")
    hub.run_set(name)
    assert order == ["shut", "set"]


def test_the_screen_does_not_wait_while_the_bench_or_the_drive_opens():
    pytest.importorskip("yaml")
    try:
        from panel.data.rover_hub import CONNECTING, RoverHub
    except ImportError as error:
        pytest.skip(str(error))
    let_open, opened, calls = threading.Event(), threading.Event(), []

    class Slow:
        """A node that takes as long to make as the test wants."""

        open = False

        def poll(self, mode, page):
            self._make()
            raise ValueError("open now")  # stands for the view

        def hold(self, keys, boost, scale, stop=False):
            self._make()
            calls.append(tuple(keys))

        def _make(self):
            if not self.open:
                assert let_open.wait(5.0)
                self.open = True

        def shut(self):
            calls.append("shut")
            opened.set()

    hub = object.__new__(RoverHub)
    hub._simulator, hub._domain, hub._scale, hub.events = "", "no dashboard here", 0.5, EventLog()
    hub._ros = SimpleNamespace(bench=Slow(), drive=Slow())
    assert hub.bench_poll("duty").problem == CONNECTING
    assert hub.bench_poll("duty").problem == CONNECTING
    hub.bench_stop()  # nothing runs yet
    hub.bench_leave()
    hub.hold(["forward"])
    assert calls == [] and not hub._ros.drive.open  # a key now drives nothing, also not later
    hub._bench_shut()  # waits for its turn, not the screen
    let_open.set()
    assert opened.wait(5.0) and calls == ["shut"]
    while hub._opener.busy:
        time.sleep(0.01)
    assert hub.bench_poll("duty").problem == "open now"
    hub.stop_driving()
    assert not hub._ros.drive.open  # a release makes no node
    hub.hold(["forward"])
    while hub._opener.busy:
        time.sleep(0.01)
    hub.hold(["forward"])
    assert calls == ["shut", (), ("forward",)]  # ready first, then the key that is still held


def test_the_rover_hub_refuses_without_a_bench():
    pytest.importorskip("yaml")
    try:
        from panel.data.rover_hub import RoverHub
    except ImportError as error:
        pytest.skip(str(error))
    hub = object.__new__(RoverHub)
    hub._domain = "no dashboard here"
    hub._simulator, hub._ros, hub._problem = "", None, "no ROS readings: run `rover build`"
    assert "no ROS" in hub.bench_poll("duty").problem
    with pytest.raises(ValueError, match="no ROS"):
        hub.bench_run("fl", {"M1": 0.1}, 1.0)
    hub.bench_leave()  # nothing to stop, nothing raised
    hub._simulator = "gazebo"
    assert "real rover" in hub.bench_poll("duty").problem


def test_capital_and_small_letters_do_the_same():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.press("W")
        assert app.screen_now.control.chosen == "fr"
        await pilot.press("M")
        assert app.screen_now.control.mode == "loops"
        await pilot.press("P")
        assert hub.calls[-1] == ("bench_stop", "fr")
        await pilot.pause(0.2)
        await pilot.press("X")
        assert hub.calls[-1] == ("brake", True)  # the app's brake key still works

    run(check)


def test_letters_in_a_box_are_not_commands_but_app_keys_still_work():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        app.screen_now.query_one("#f-first", Input).focus()
        await pilot.pause(0.2)
        await pilot.press("d", "g")
        assert not [c for c in hub.calls if c[0] == "bench_run"]
        await pilot.press("x")
        assert hub.calls[-1] == ("brake", True)
        await pilot.press("1")
        assert (
            app.screen_now.query_one("#f-first", Input).value == "1"
        )  # it was selected: a digit replaces it

    run(check)


def test_keys_work_with_the_focus_on_the_tab_bar():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        app.set_focus(None)
        app.query_one("Tabs").focus()
        for key in "dDsSgG":  # a driving habit from the Overview must not spin a wheel
            await pilot.press(key)
        assert not [c for c in hub.calls if c[0] in ("bench_run",)]
        await pilot.press("p")
        assert hub.calls[-1] == ("bench_stop", "fl")
        await pilot.press("escape")
        assert hub.calls[-1] == ("bench_stop", None)

    run(check)


def test_the_readings_show_the_chosen_wheel():
    async def check(app, pilot, hub, clock):
        await pilot.pause(0.3)
        text = app.screen_now.query_one("#bench-readings", Static).render().plain
        for word in ("M1 steer", "M2 drive", "M2 current", "hash 0x1a2b", "switches"):
            assert word in text
        await pilot.press("w")
        await pilot.pause(0.3)
        assert "0x1a2c" in app.screen_now.query_one("#bench-readings", Static).render().plain

    run(check)


@pytest.mark.parametrize("size", [(100, 30), (140, 40)])
@pytest.mark.parametrize("mode", ["duty", "loops"])
def test_the_bench_fits_without_scrolling(size, mode):
    async def check(app, pilot, hub, clock):
        if mode == "loops":
            await pilot.press("m")
        await pilot.pause(0.3)
        shown = [w for w in app.screen.query("*") if w.display and w.size.height]
        assert [w for w in shown if w.show_vertical_scrollbar or w.show_horizontal_scrollbar] == []
        screen = app.screen.region
        assert all(screen.contains_region(w.region) for w in shown if w.region.area)
        assert app.screen.max_scroll_y == 0 and app.screen.max_scroll_x == 0
        assert isinstance(app.screen_now, BenchScreen)

    run(check, size)


def test_the_form_reads_numbers_as_the_dashboard_does():
    assert BenchForm.values({"M2": " 0.2 "}) == {"M2": 0.2}
    with pytest.raises(ValueError, match="M1: '' is not a number"):
        BenchForm.values({"M1": ""})
    with pytest.raises(ValueError, match="'nan'"):
        BenchForm.number("M1", "nan")


def test_the_control_gives_back_the_reason_and_the_view_is_frozen():
    hub = FakeHub(FakeClock())
    control = BenchControl(hub, BenchFiles.boards())
    assert control.stop_all() == ""
    control.poll()
    assert "brake" in control.run({"M1": "0.1"}, "1")
    view = BenchView.closed("no ROS")
    with pytest.raises(AttributeError):
        view.problem = "x"


def shown_boxes(app):
    """The labels of the boxes on the form, and the buttons that run something."""
    screen = app.screen_now
    fields = [screen.query_one(f"#{name}").parent for name in ("f-first", "f-second", "f-secs")]
    labels = [f.query_one(Label).render().plain for f in fields if f.display]
    buttons = [screen.query_one(f"#{name}", Button) for name in ("b-first", "b-second", "b-all")]
    return labels, [str(b.label) for b in buttons if b.display]


def test_every_board_is_a_name_in_the_row_and_has_the_same_form():
    async def check(app, pilot, hub, clock):
        for name in ("fl", "fr", "bl", "br", "wrist", "base", "gripper", "shoulder", "elbow"):
            assert app.screen_now.query_one(f"#bench-board-{name}").region.width
        assert shown_boxes(app) == (
            ["M1 duty", "M2 duty", "seconds"],
            ["M1", "M2", "Both"],
        )
        await pilot.click("#bench-board-wrist")
        assert shown_boxes(app)[0] == ["M1 duty", "M2 duty", "seconds"]
        await pilot.click("#bench-board-shoulder")
        assert shown_boxes(app) == (["Speed turn/s", "seconds"], ["Run"])

        await pilot.click("#bench-board-gripper")  # its servo moves with every run
        assert shown_boxes(app) == (["M1 duty", "Servo of 1", "seconds"], ["Run"])

    run(check)


def test_the_names_of_the_motors_are_never_cut():
    async def check(app, pilot, hub, clock):
        for board in ("wrist", "fl", "elbow"):
            await pilot.click(f"#bench-board-{board}")
            await pilot.pause()
            screen = app.screen_now
            for name in ("#b-first", "#b-second", "#b-all"):
                button = screen.query_one(name, Button)
                if button.display:
                    assert button.size.width >= len(str(button.label)) + 2, button.label
            for name in ("#f-first", "#f-second"):
                label = screen.query_one(name).parent.query_one(Label)
                assert label.parent.display is False or label.size.width > len(str(label.render()))

    run(check)


def test_the_arm_boards_run_within_their_own_limits():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#bench-board-elbow")
        await type_into(app, pilot, "f-first", "0.6")
        await pilot.click("#b-all")
        assert "Speed is at most 0.5 turn/s" in reason(app)
        await type_into(app, pilot, "f-first", "-0.3")
        await pilot.click("#b-all")
        assert hub.calls[-1] == ("bench_run", "elbow", {"Speed": -0.3}, 1.0)
        assert running(hub, "elbow")
        await pilot.press("space")
        assert not running(hub, "elbow")

    run(check)


def test_a_board_keeps_what_was_typed_for_it_and_never_gets_anothers():
    async def check(app, pilot, hub, clock):
        await type_into(app, pilot, "f-first", "0.35")
        await pilot.click("#bench-board-base")
        assert app.screen_now.query_one("#f-first", Input).value == "0.1"
        await pilot.click("#bench-board-fl")
        assert app.screen_now.query_one("#f-first", Input).value == "0.35"

    run(check)


def test_the_graph_draws_what_the_board_reports():
    async def check(app, pilot, hub, clock):
        await pilot.click("#bench-board-wrist")
        await pilot.pause(0.5)
        screen = app.screen_now
        traces = screen.history.traces(screen.control.board, time.monotonic())
        assert [name for name, *_ in traces] == ["M1 encoder", "M2 encoder"]
        assert len(traces[0][2].values) > 1

    run(check)


def test_moving_the_mouse_keeps_the_bench_open():
    async def check(app, pilot, hub, clock):
        for place in ("#tabs", BenchScreen, "#tabs"):
            await pilot.hover(place)
            await pilot.pause(0.1)
        assert ("bench_leave",) not in hub.calls

    run(check)
