"""The Bench screen on Textual's test pilot, with a FakeHub whose bench is BenchSession."""

import asyncio
from types import SimpleNamespace

import pytest

pytest.importorskip("textual")
pytest.importorskip("textual_plotext")

from textual.widgets import Input, Static  # noqa: E402

from panel.app import PanelApp  # noqa: E402
from panel.data.bench_data import BenchControl, BenchForm, BenchView  # noqa: E402
from panel.data.hub import FakeHub  # noqa: E402
from panel.screens.bench import BenchScreen  # noqa: E402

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
    return hub.bench_poll("duty").wheel(wheel).active


async def type_into(app, pilot, field, text):
    app.screen_now.query_one(f"#{field}", Input).value = text
    await pilot.pause(0.05)  # the box takes the value before the next click


def reason(app):
    return app.screen_now.query_one("#bench-reason", Static).render().plain


def test_the_inputs_reach_the_hub_with_their_numbers():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await type_into(app, pilot, "f-drive", "0.1")
        await type_into(app, pilot, "f-steer", "0.3")
        await type_into(app, pilot, "f-secs", "1.5")
        await pilot.click("#b-both")
        await pilot.click("#bench-wheel-br")
        await pilot.click("#b-drive")
        calls = [c for c in hub.calls if c[0] == "bench_duty"]
        assert calls == [("bench_duty", "fl", 0.1, 0.3, 1.5), ("bench_duty", "br", 0.1, 0.0, 1.5)]
        assert running(hub, "fl") and running(hub, "br")
        await pilot.click("#b-steer")
        assert hub.calls[-1] == ("bench_duty", "br", 0.0, 0.3, 1.5)

    run(check)


def test_the_angle_and_speed_mode_sends_both_numbers():
    async def check(app, pilot, hub, clock):
        hub.process_up("loops")
        await pilot.press("m")
        await pilot.pause(0.2)
        await type_into(app, pilot, "f-theta", "-20")
        await type_into(app, pilot, "f-omega", "1.5")
        await pilot.click("#b-send")
        assert ("bench_setpoint", "fl", -20.0, 1.5) in hub.calls
        clock.now += 0.05  # the next send is due
        await pilot.pause(0.3)
        assert hub.bench.setpoints  # the node got it
        await pilot.click("#b-stop-loops")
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
        await type_into(app, pilot, "f-drive", "0.9")
        await pilot.click("#b-drive")
        assert "at most 0.4" in reason(app)
        await type_into(app, pilot, "f-drive", "abc")
        await pilot.click("#b-drive")
        assert "'abc' is not a number" in reason(app)
        await type_into(app, pilot, "f-drive", "0.2")
        await pilot.click("#b-drive")
        await pilot.pause(0.2)
        assert "at most" not in reason(app) and running(hub)
        hub.request_brake(True)
        await pilot.click("#b-drive")
        assert reason(app) == "the brake is engaged"

    run(check)


@pytest.mark.parametrize("key", ["space", "escape"])
def test_space_and_escape_stop_every_wheel_also_inside_an_input(key):
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-drive")
        await pilot.click("#bench-wheel-fr")
        await pilot.click("#b-drive")
        assert running(hub, "fl") and running(hub, "fr")
        app.screen_now.query_one("#f-drive", Input).focus()
        await pilot.pause(0.05)
        await pilot.press(key)
        assert hub.calls[-1] == ("bench_stop", None)
        assert not running(hub, "fl") and not running(hub, "fr")
        assert app.screen_now.query_one("#f-drive", Input).value == "0.20"  # no space typed

    run(check)


def test_stop_all_button_and_stop_wheel():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-drive")
        await pilot.press("p")
        assert hub.calls[-1] == ("bench_stop", "fl") and not running(hub)
        await pilot.click("#b-drive")
        await pilot.click("#bench-stop-all")
        assert hub.calls[-1] == ("bench_stop", None) and not running(hub)

    run(check)


def test_leaving_the_screen_stops_the_wheels():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-drive")
        assert running(hub)
        await pilot.press("f1")
        await pilot.pause(0.1)
        assert ("bench_leave",) in hub.calls
        assert not running(hub)

    run(check)


def test_the_deadman_stops_the_wheels_when_the_polls_stop():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-drive")
        sent = len(hub.bench.duties)
        clock.now += 1.5  # nobody polls
        hub.bench.tick()
        assert not hub.bench.session._duty.running("fl")
        assert len(hub.bench.duties) > sent  # the zeros went out

    run(check)


@pytest.mark.parametrize("name", ["full", "bench", "stop"])
def test_a_set_stops_the_bench_first(name):
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.click("#b-drive")
        assert running(hub)
        hub.run_set(name)
        assert not hub.bench.session._duty.running("fl")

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
    assert "no ROS" in hub.bench_poll("duty").problem
    with pytest.raises(ValueError, match="no ROS"):
        hub.bench_duty("fl", 0.1, 0.0, 1.0)
    hub.bench_leave()  # nothing to stop, nothing raised
    hub._simulator = "gazebo"
    assert "real rover" in hub.bench_poll("duty").problem


def test_capital_and_small_letters_do_the_same():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        await pilot.press("W")
        assert app.screen_now.control.wheel == "fr"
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
        app.screen_now.query_one("#f-drive", Input).focus()
        await pilot.pause(0.2)
        await pilot.press("d", "g")
        assert not [c for c in hub.calls if c[0] == "bench_duty"]
        await pilot.press("x")
        assert hub.calls[-1] == ("brake", True)
        await pilot.press("1")
        assert (
            app.screen_now.query_one("#f-drive", Input).value == "1"
        )  # it was selected: a digit replaces it

    run(check)


def test_keys_work_with_the_focus_on_the_tab_bar():
    async def check(app, pilot, hub, clock):
        hub.request_brake(False)
        app.set_focus(None)
        app.query_one("Tabs").focus()
        for key in "dDsSgG":  # a driving habit from the Overview must not spin a wheel
            await pilot.press(key)
        assert not [c for c in hub.calls if c[0] in ("bench_duty", "bench_setpoint")]
        await pilot.press("p")
        assert hub.calls[-1] == ("bench_stop", "fl")
        await pilot.press("escape")
        assert hub.calls[-1] == ("bench_stop", None)

    run(check)


def test_the_readings_show_the_chosen_wheel():
    async def check(app, pilot, hub, clock):
        await pilot.pause(0.3)
        text = app.screen_now.query_one("#bench-readings", Static).render().plain
        for word in ("steer", "current", "heartbeat hash 0x1a2b", "state", "limits"):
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
    assert BenchForm.duty("steer", "9", " 0.2 ", "3") == (0.0, 0.2, 3.0)
    assert BenchForm.setpoint("angle", "10", "x") == (10.0, None)
    with pytest.raises(ValueError, match="seconds: '' is not a number"):
        BenchForm.duty("drive", "0.1", "0", "")
    with pytest.raises(ValueError, match="'nan'"):
        BenchForm.number("drive", "nan")


def test_the_control_gives_back_the_reason_and_the_view_is_frozen():
    hub = FakeHub(FakeClock())
    control = BenchControl(hub)
    assert control.stop_all() == ""
    control.poll()
    assert "brake" in control.duty("drive", "0.1", "0", "1")
    view = BenchView.closed("no ROS")
    with pytest.raises(AttributeError):
        view.problem = "x"
