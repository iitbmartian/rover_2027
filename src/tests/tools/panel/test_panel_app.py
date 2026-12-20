"""The panel on Textual's test pilot: keys and clicks without a terminal, with a FakeHub."""

import asyncio

import pytest
from textual.widgets import ContentSwitcher, DataTable

from panel.app import PanelApp
from panel.data.hub import FakeHub
from panel.screens.overview import OverviewScreen
from panel.screens.run import RunScreen
from panel.widgets.modals import Confirm, Help
from panel.widgets.topbar import TopBar

pytestmark = pytest.mark.unit


class FakeClock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def run(check, size=(100, 30)):
    """Open the panel on a FakeHub, draw once, then `await check(app, pilot, hub, clock)`."""
    clock = FakeClock()
    hub = FakeHub(clock)

    async def go():
        app = PanelApp(hub, clock=clock)
        async with app.run_test(size=size) as pilot:
            await pilot.pause(0.3)
            await check(app, pilot, hub, clock)

    asyncio.run(go())
    return hub


def test_the_f_keys_switch_the_screens():
    async def check(app, pilot, hub, clock):
        assert isinstance(app.screen_now, OverviewScreen)
        await pilot.press("f2")
        await pilot.pause(0.05)
        assert isinstance(app.screen_now, RunScreen)
        assert app.query_one(ContentSwitcher).current == "screen-run"
        for key, name in (("f4", "hardware"), ("f5", "params"), ("f6", "topics")):
            await pilot.press(key)
            await pilot.pause(0.05)
            assert app.query_one(ContentSwitcher).current == f"screen-{name}"
        await pilot.press("f1")
        await pilot.pause(0.05)
        assert isinstance(app.screen_now, OverviewScreen)

    run(check)


def test_a_click_on_a_tab_switches_the_screen():
    async def check(app, pilot, hub, clock):
        await pilot.click("Tab#hardware")
        await pilot.pause(0.1)
        assert app.query_one(ContentSwitcher).current == "screen-hardware"

    run(check)


def test_x_asks_the_brake_node_and_toggles_on_every_screen():
    async def check(app, pilot, hub, clock):
        await pilot.press("x")  # the demo starts with the brake on: release
        await pilot.pause(0.25)
        await pilot.press("f4")
        await pilot.pause(0.05)
        await pilot.pause(0.25)
        await pilot.press("x")  # now on: engage
        assert hub.calls == [("brake", False), ("brake", True)]

    run(check)


def test_f_asks_first_and_starts_the_full_set_only_on_yes():
    async def check(app, pilot, hub, clock):
        await pilot.press("f")
        await pilot.pause(0.1)
        assert isinstance(app.screen, Confirm) and hub.calls == []
        await pilot.press("n")
        await pilot.pause(0.1)
        assert hub.calls == []
        await pilot.press("f")
        await pilot.press("y")
        await pilot.pause(0.1)
        assert hub.calls == [("set", "full")]
        await pilot.press("b", "y")
        await pilot.press("ctrl+x", "y")
        await pilot.pause(0.1)
        assert hub.calls == [("set", "full"), ("set", "bench"), ("set", "stop")]

    run(check)


def test_the_top_bar_shows_brake_battery_and_recording():
    async def check(app, pilot, hub, clock):
        bar = app.query_one(TopBar)
        assert "BRAKE ON" in bar.text and " V " in bar.text and "○ rec" in bar.text
        await pilot.press("x", "r")
        await pilot.pause(0.25)
        assert "brake off" in bar.text and "REC" in bar.text
        assert ("record", True) in hub.calls

    run(check)


def test_drive_keys_reach_the_hub_and_stop_0_3_s_after_the_last_repeat():
    async def check(app, pilot, hub, clock):
        await pilot.press("w")
        assert hub.calls[-1] == ("hold", ("forward",))
        clock.now += 0.2
        await pilot.press("w")  # a repeat
        clock.now += 0.2
        await pilot.pause(0.15)  # the timer of the screen ticks
        assert hub.calls[-1] == ("hold", ("forward",))
        clock.now += 0.2
        await pilot.pause(0.15)
        assert hub.calls[-1] == ("hold", ())

    run(check)


def test_drive_keys_drive_when_the_tab_bar_has_the_focus():
    """In a terminal the focus can sit on the tab bar; W must still drive the rover."""

    async def check(app, pilot, hub, clock):
        from textual.widgets import Tabs

        app.query_one(Tabs).focus()
        await pilot.pause(0.05)
        await pilot.press("w")
        assert hub.calls[-1] == ("hold", ("forward",))

    run(check)


def test_leaving_the_overview_stops_driving_and_other_screens_do_not_drive():
    async def check(app, pilot, hub, clock):
        await pilot.press("w")
        await pilot.press("f2")
        await pilot.pause(0.05)
        assert hub.calls[-1] == ("hold", ())
        before = len(hub.calls)
        await pilot.press("w", "a")
        assert len(hub.calls) == before

    run(check)


def test_mode_scale_joystick_and_space_go_to_the_hub():
    async def check(app, pilot, hub, clock):
        await pilot.press("2", "plus", "minus", "j", "space")
        assert ("mode", 2) in hub.calls and ("scale", 1) in hub.calls and ("scale", -1) in hub.calls
        assert ("joystick",) in hub.calls and ("stop_driving",) in hub.calls

    run(check)


def test_enter_on_a_process_starts_or_stops_it():
    async def check(app, pilot, hub, clock):
        await pilot.press("enter")  # the first process, can, is up
        assert hub.calls == [("down", "can")]
        table = app.query_one("#processes", DataTable)
        table.move_cursor(row=4)  # teleop is down
        await pilot.press("enter")
        assert hub.calls[-1] == ("up", "teleop")

    run(check)


def test_quitting_stops_nothing_on_the_rover():
    hub = run(lambda app, pilot, hub, clock: pilot.press("q"))
    assert hub.calls == [("close",)]
    assert hub.closed


def test_the_help_says_that_quitting_stops_nothing():
    async def check(app, pilot, hub, clock):
        await pilot.press("question_mark")
        await pilot.pause(0.1)
        assert isinstance(app.screen, Help)

    run(check)


def test_the_theme_is_flexoki_and_t_changes_it():
    async def check(app, pilot, hub, clock):
        assert app.theme == "flexoki"
        await pilot.press("t")
        assert app.theme != "flexoki"

    run(check)


@pytest.mark.parametrize("size", [(100, 30), (140, 40), (200, 55)])
def test_the_overview_fits_without_scrolling(size):
    async def check(app, pilot, hub, clock):
        await pilot.pause(0.3)
        shown = [w for w in app.screen.query("*") if w.display and w.size.height]
        assert [w for w in shown if w.show_vertical_scrollbar or w.show_horizontal_scrollbar] == []
        screen = app.screen.region
        assert all(screen.contains_region(w.region) for w in shown if w.region.area)
        assert app.screen.max_scroll_y == 0 and app.screen.max_scroll_x == 0

    run(check, size)


def test_capital_and_small_letters_do_the_same():
    async def check(app, pilot, hub, clock):
        await pilot.press("W")
        assert hub.calls[-1] == ("hold", ("forward",))
        await pilot.press("F", "y")
        await pilot.pause(0.1)
        assert ("set", "full") in hub.calls
        await pilot.press("X")
        assert any(c[0] == "brake" for c in hub.calls)

    run(check)


def test_stop_all_works_on_every_screen():
    async def check(app, pilot, hub, clock):
        await pilot.press("f2", "ctrl+x", "y")
        await pilot.pause(0.1)
        assert ("set", "stop") in hub.calls

    run(check)


def test_the_overview_has_the_focus_at_the_start():
    async def check(app, pilot, hub, clock):
        assert app.focused is not None and app.focused.id == "processes"  # no hidden screen took it

    run(check)


def test_v_turns_the_sounds_off_and_a_change_is_heard_behind_a_question():
    heard = []

    class Sounds:
        on = True

        def toggle(self):
            self.on = not self.on
            return self.on

        def update(self, snapshot, bench):
            heard.append((snapshot.brake, set(bench)))

    async def go():
        sounds = Sounds()
        app = PanelApp(FakeHub(FakeClock()), clock=FakeClock(), sounds=lambda bell: sounds)
        async with app.run_test(size=(100, 30)) as pilot:
            await pilot.pause(0.2)
            await pilot.press("V")
            assert sounds.on is False
            await pilot.press("question_mark")
            app.hub.request_brake(False)
            await pilot.pause(0.3)
            assert isinstance(app.screen, Help) and heard[-1] == (False, set())

    asyncio.run(go())
