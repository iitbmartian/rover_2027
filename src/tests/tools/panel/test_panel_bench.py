"""The Bench screen on Textual's test pilot, with a FakeHub whose bench is BenchSession on a fake
bench node."""

import asyncio
import time
from types import SimpleNamespace

import pytest
from textual.widgets import Button, Input, Label, Static

from panel.app import PanelApp
from panel.data.bench_data import BenchBoard, BenchControl, BenchFiles, BenchForm, BenchView
from panel.data.hub import FakeHub
from panel.screens.bench import BenchScreen
from panel.widgets.bench_words import BenchWords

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
    return hub.bench_poll().board(wheel).active


async def press(app, pilot, button):
    """Click a button once it shows its last press no more: Textual drops a click before that."""
    while app.screen_now.query_one(button).has_class("-active"):
        await pilot.pause(0.02)
    await pilot.click(button)


async def until(pilot, check, what):
    """Wait for what the next refreshes of the screen bring, at most 5 s."""
    end = time.monotonic() + 5.0
    while not check():
        assert time.monotonic() < end, f"no {what}"
        await pilot.pause(0.05)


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
        await press(app, pilot, "#b-all")
        await press(app, pilot, "#bench-board-br")  # its own boxes, with their start values
        await press(app, pilot, "#b-first")
        calls = [c for c in hub.calls if c[0] == "bench_run"]
        assert calls[0] == ("bench_run", "fl", {"motor1": 0.1, "motor2": 0.3}, 1.5)
        assert running(hub, "fl") and running(hub, "br")
        await press(app, pilot, "#b-second")
        assert calls[1] == ("bench_run", "br", {"motor1": 0.2}, 2.0)
        assert hub.calls[-1] == ("bench_run", "br", {"motor2": 0.2}, 2.0)

    run(check)


def test_the_typed_duties_reach_the_node_as_they_are():
    async def check(app, pilot, hub, clock):
        await type_into(app, pilot, "f-first", "-0.1")
        await type_into(app, pilot, "f-second", "0.3")
        await press(app, pilot, "#b-all")
        goal = hub.bench.goals[-1]
        assert (goal.board, goal.motor1_duty, goal.motor2_duty) == ("fl", -0.1, 0.3)
        await press(app, pilot, "#b-stop")
        assert hub.calls[-1] == ("bench_stop", "fl")

    run(check)


def test_a_refused_value_shows_the_reason():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await type_into(app, pilot, "f-first", "1.5")
        await press(app, pilot, "#b-first")
        assert "at most 1 duty" in reason(app)
        await type_into(app, pilot, "f-first", "abc")
        await press(app, pilot, "#b-first")
        assert "'abc' is not a number" in reason(app)
        await type_into(app, pilot, "f-first", "0.2")
        await press(app, pilot, "#b-first")
        await until(pilot, lambda: running(hub), "run")
        assert "at most" not in reason(app) and "not a number" not in reason(app)
        hub.request_brake(True)  # above the Bench: it ends the run and refuses the next
        await until(pilot, lambda: "the brake was engaged" in reason(app), "end at the brake")
        assert not running(hub)
        await press(app, pilot, "#b-first")
        await until(pilot, lambda: "the brake is engaged" in reason(app), "refusal")
        assert not running(hub)

    run(check)


@pytest.mark.parametrize("key", ["space", "escape"])
def test_space_and_escape_stop_every_wheel_also_inside_an_input(key):
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await press(app, pilot, "#b-first")
        await press(app, pilot, "#bench-board-fr")
        await press(app, pilot, "#b-first")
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
        await press(app, pilot, "#b-first")
        await pilot.press("p")
        assert hub.calls[-1] == ("bench_stop", "fl") and not running(hub)
        await press(app, pilot, "#b-first")
        await press(app, pilot, "#bench-stop-all")
        assert hub.calls[-1] == ("bench_stop", None) and not running(hub)

    run(check)


def test_leaving_the_screen_stops_the_wheels():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await press(app, pilot, "#b-first")
        assert running(hub)
        await pilot.press("f1")
        await pilot.pause(0.1)
        assert ("bench_leave",) in hub.calls
        assert not running(hub)

    run(check)


def test_the_deadman_stops_the_wheels_when_the_polls_stop():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await press(app, pilot, "#b-first")
        clock.now += 1.5  # nobody polls
        hub.bench.tick()
        board = hub.bench_poll().board("fl")
        assert not board.active and board.outcome == "stopped"  # the goal was cancelled

    run(check)


@pytest.mark.parametrize("name", ["full", "bench", "stop"])
def test_a_set_stops_the_bench_first(name):
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await press(app, pilot, "#b-first")
        assert running(hub)
        hub.run_set(name)
        assert not running(hub)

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
    hub._simulator = ""
    hub._ros = SimpleNamespace(bench=SimpleNamespace(shut=lambda: order.append("shut")))
    hub._settings = SimpleNamespace(sets={"full": [], "bench": []})
    hub._processes_action = lambda *args: order.append("set")
    hub.run_set(name)
    assert order == ["shut", "set"]


def test_the_rover_hub_refuses_without_a_bench():
    pytest.importorskip("yaml")
    try:
        from panel.data.rover_hub import RoverHub
    except ImportError as error:
        pytest.skip(str(error))
    hub = object.__new__(RoverHub)
    hub._simulator, hub._ros, hub._problem = "", None, "no ROS readings: run `rover build`"
    assert "no ROS" in hub.bench_poll().problem
    with pytest.raises(ValueError, match="no ROS"):
        hub.bench_run("fl", {"motor2": 0.1}, 1.0)
    hub.bench_leave()  # nothing to stop, nothing raised
    hub._simulator = "gazebo"
    assert "real rover" in hub.bench_poll().problem


def test_capital_and_small_letters_do_the_same():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.press("W")
        assert app.screen_now.control.chosen == "fr"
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
        for word in ("motor1.magnet", "motor2.encoder", "motor1.current", "6699 count"):
            assert word in text
        assert "steer" not in text and "deg" not in text
        await pilot.press("w")
        await pilot.pause(0.3)
        assert "6700" in app.screen_now.query_one("#bench-readings", Static).render().plain

    run(check)


@pytest.mark.parametrize("size", [(100, 30), (140, 40)])
def test_the_bench_fits_without_scrolling(size):
    async def check(app, pilot, hub, clock):
        await pilot.pause(0.3)
        shown = [w for w in app.screen.query("*") if w.display and w.size.height]
        assert [w for w in shown if w.show_vertical_scrollbar or w.show_horizontal_scrollbar] == []
        screen = app.screen.region
        assert all(screen.contains_region(w.region) for w in shown if w.region.area)
        assert app.screen.max_scroll_y == 0 and app.screen.max_scroll_x == 0
        assert isinstance(app.screen_now, BenchScreen)

    run(check, size)


def test_the_readings_show_the_time_left_and_who_commands_the_board():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await press(app, pilot, "#b-first")
        clock.now += 0.5
        await pilot.pause(0.3)
        text = app.screen_now.query_one("#bench-readings", Static).render().plain
        assert text.startswith("running, 1.5 s left, source bench")
        clock.now += 2.0
        await pilot.pause(0.3)
        text = app.screen_now.query_one("#bench-readings", Static).render().plain
        assert text.startswith("last run finished")

    run(check)


def test_a_run_the_bench_node_refused_shows_its_reason():
    board = BenchBoard("br", outcome="refused: motor1 runs at most 5 s")
    assert BenchWords.reason("", BenchView(), board).plain == "refused: motor1 runs at most 5 s"
    assert BenchWords.reason("", BenchView(blocker="no bench node"), board).plain == "no bench node"


def test_a_run_that_something_else_ended_shows_why_and_a_finished_one_does_not():
    ended = BenchBoard("br", outcome="stopped: its limit was lowered")
    assert BenchWords.reason("", BenchView(), ended).plain == "stopped: its limit was lowered"
    finished = BenchBoard("br", outcome="finished")
    assert BenchWords.reason("", BenchView(), finished).plain.startswith("ready.")


def test_the_form_reads_numbers_as_the_dashboard_does():
    assert BenchForm.values({"motor1": " 0.2 "}) == {"motor1": 0.2}
    with pytest.raises(ValueError, match="motor2: '' is not a number"):
        BenchForm.values({"motor2": ""})
    with pytest.raises(ValueError, match="'nan'"):
        BenchForm.number("motor2", "nan")


def test_the_control_gives_back_the_reason_and_the_view_is_frozen():
    hub = FakeHub(FakeClock())
    control = BenchControl(hub, BenchFiles.boards())
    assert control.stop_all() == ""
    control.poll()
    assert "has no drive" in control.run({"drive": "0.1"}, "1")
    assert control.run({"motor2": "0.1"}, "1") == ""  # sent: the bench node answers, not the panel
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
        for name in ("fl", "fr", "bl", "br", "wrist", "base", "shoulder", "elbow"):
            assert app.screen_now.query_one(f"#bench-board-{name}").region.width
        assert shown_boxes(app) == (
            ["motor1 duty", "motor2 duty", "seconds"],
            ["Motor1", "Motor2", "Both"],
        )
        await press(app, pilot, "#bench-board-wrist")
        assert shown_boxes(app)[0] == ["motor1 duty", "motor2 duty", "seconds"]
        await press(app, pilot, "#bench-board-shoulder")
        assert shown_boxes(app) == (["input_velocity turn/s", "seconds"], ["Run"])

    run(check)


def test_the_names_of_the_motors_are_never_cut():
    async def check(app, pilot, hub, clock):
        for board in ("wrist", "fl", "elbow"):
            await press(app, pilot, f"#bench-board-{board}")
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
        await press(app, pilot, "#bench-board-elbow")
        await type_into(app, pilot, "f-first", "0.6")
        await press(app, pilot, "#b-all")
        assert "input_velocity is at most 0.5 turn/s" in reason(app)
        await type_into(app, pilot, "f-first", "-0.3")
        await press(app, pilot, "#b-all")
        assert hub.calls[-1] == ("bench_run", "elbow", {"input_velocity": -0.3}, 1.0)
        assert running(hub, "elbow")
        await pilot.press("space")
        assert not running(hub, "elbow")

    run(check)


def test_a_board_keeps_what_was_typed_for_it_and_never_gets_anothers():
    async def check(app, pilot, hub, clock):
        await type_into(app, pilot, "f-first", "0.35")
        await press(app, pilot, "#bench-board-base")
        assert app.screen_now.query_one("#f-first", Input).value == "0.1"
        await press(app, pilot, "#bench-board-fl")
        assert app.screen_now.query_one("#f-first", Input).value == "0.35"

    run(check)


def test_the_graph_draws_what_the_board_reports():
    async def check(app, pilot, hub, clock):
        await press(app, pilot, "#bench-board-wrist")
        await pilot.pause(0.5)
        screen = app.screen_now
        traces = screen.history.traces(screen.control.board, time.monotonic())
        assert [name for name, *_ in traces] == ["motor1.angle", "motor2.angle"]
        assert len(traces[0][2].values) > 1

    run(check)
