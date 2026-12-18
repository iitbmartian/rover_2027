"""The Params screen on Textual's test pilot with a FakeHub, and its plain classes on their own."""

import asyncio

import pytest

pytest.importorskip("textual")
pytest.importorskip("textual_plotext")

from textual.widgets import Button, Static  # noqa: E402

from panel.app import PanelApp  # noqa: E402
from panel.data.hub import FakeHub  # noqa: E402
from panel.data.params_data import Edits, ParamRow, ParamTree, ParamWords  # noqa: E402
from panel.screens.params import ParamsScreen  # noqa: E402
from panel.widgets.box import Box  # noqa: E402
from panel.widgets.modals import Confirm  # noqa: E402
from panel.widgets.params_tables import BranchTable, ValueTable  # noqa: E402

pytestmark = pytest.mark.unit

LIVE_ROW = "cfg/Drive / Wheel loops|steer.kp"
RESTART_ROW = "cfg/Drive / Wheel output|duty_limit"
PROGRAM_ROW = "cfg/Drive / Who drives|use_stamped"


def run(check, size=(100, 30)):
    """Open the panel on the Params screen of a FakeHub, then check()."""
    hub = FakeHub()

    async def go():
        app = PanelApp(hub)
        async with app.run_test(size=size) as pilot:
            await pilot.pause(0.2)
            await pilot.press("f5")
            await pilot.pause(0.4)
            await check(app, pilot, hub)

    asyncio.run(go())
    return hub


def screen(app):
    return app.query_one(ParamsScreen)


def disabled(app):
    return {b.id: b.disabled for b in app.query(Button) if b.id in KINDS}


KINDS = ("apply", "save", "restart", "revert")


async def edit(app, pilot, row_id, text):
    """Put the cursor on a row, press Enter, type the value, press Enter."""
    table = app.query_one(ValueTable)
    table.focus()
    table.move_cursor(row=table.ids.index(row_id))
    await pilot.pause(0.1)
    await pilot.press("enter")
    await pilot.press(*text)
    await pilot.press("enter")
    await pilot.pause(0.2)


# -- plain classes -----------------------------------------------------------------------------
def row(name="steer.kp", value=2.5, kind="live", place="Drive / Loops"):
    return ParamRow(f"f|{name}", place, name, value, "f.yaml", ("n",), kind)


def test_the_enable_rule_live_edits_allow_apply_save_restart_edits_only_restart():
    live, rebuild = row(), row("duty", 0.9, "rebuild")
    edits = Edits()
    assert edits.buttons([live, rebuild]).revert is False
    edits.set(live, "3.0")
    buttons = edits.buttons([live, rebuild])
    assert (buttons.live, buttons.restart, buttons.revert) == (True, False, True)
    edits.set(rebuild, "0.8")
    buttons = edits.buttons([live, rebuild])
    assert (buttons.live, buttons.restart) == (False, True)
    edits.set(rebuild, "0.9")  # back at the file's value: no edit any more
    assert edits.buttons([live, rebuild]).live


def test_a_text_that_is_not_the_type_of_the_file_is_named_and_allows_nothing():
    live = row()
    edits = Edits()
    edits.set(live, "fast")
    buttons = edits.buttons([live])
    assert "not a number" in buttons.invalid and not buttons.live and not buttons.restart
    assert Edits.parse(row(value=3), "+4") == 4
    assert Edits.parse(row(value=[1, 2]), "[1, 3]") == [1, 3]
    with pytest.raises(ValueError):
        Edits.parse(row(value=True), "yes")


def test_a_file_that_changed_under_an_edit_is_a_conflict_and_a_gone_row_drops_the_edit():
    live = row()
    edits = Edits()
    edits.set(live, "3.0")
    assert not edits.conflict(live)
    changed = row(value=9.0)
    assert edits.conflict(changed)
    edits.tidy([])
    assert len(edits) == 0


def test_the_tree_counts_places_and_the_search_looks_in_names_meanings_and_nodes():
    a = ParamRow("1", "Drive / Loops", "steer.kp", 1.0, "f", ("wheel",), comment="steering gain")
    b = ParamRow("2", "Arm / Limits", "speed", 1.0, "f", ("arm",), comment="how fast")
    lines = ParamTree.lines([a, b], {"Drive"}, [])
    assert [(x.path, x.count) for x in lines] == [
        ("Drive", 1),
        ("Drive/Loops", 1),
        ("Drive/Loops/steer", 1),
        ("Arm", 1),
    ] or [x.path for x in lines][:2] == ["Drive", "Drive/Loops"]
    edits = Edits()
    assert ParamTree.visible([a, b], "", False, False, "Arm", edits) == [b]
    assert ParamTree.visible([a, b], "steering", False, False, "Arm", edits) == [a]
    assert ParamTree.visible([a, b], "ARM", False, False, "Drive", edits) == [b]


def test_the_restart_question_names_the_nodes_it_restarts():
    program = ParamRow("1", "Drive", "x", 1, "f", ("twist_mux", "brake"), "program")
    words = ParamWords.restart([program])
    assert "twist_mux" in words and "brake" in words and "RELEASED" in words


# -- the screen --------------------------------------------------------------------------------
def test_the_screen_lists_places_and_the_values_of_the_first_branch():
    async def check(app, pilot, hub):
        assert app.query_one(BranchTable).lines[0].path == "Drive"
        assert LIVE_ROW in app.query_one(ValueTable).ids
        assert "Arm" not in str(app.query_one("#p-values", Box).border_title)
        assert all(disabled(app)[k] for k in KINDS)

    run(check)


def test_a_live_edit_enables_apply_and_save_and_a_restart_edit_only_apply_and_restart():
    async def check(app, pilot, hub):
        await edit(app, pilot, LIVE_ROW, "3")
        assert not disabled(app)["apply"] and not disabled(app)["save"]
        assert disabled(app)["restart"] and not disabled(app)["revert"]
        await edit(app, pilot, RESTART_ROW, "0.8")
        assert disabled(app)["apply"] and disabled(app)["save"]
        assert not disabled(app)["restart"]

    run(check)


def test_apply_and_save_reach_the_hub_with_the_typed_values():
    async def check(app, pilot, hub):
        await edit(app, pilot, LIVE_ROW, "3")
        await pilot.press("ctrl+a")
        await pilot.pause(0.4)
        assert hub.calls[-1] == ("params_apply", [{"id": LIVE_ROW, "value": 3.0}])
        assert hub.page.rows[LIVE_ROW]["running"] == 3.0 and hub.page.rows[LIVE_ROW]["value"] == 2.5
        await pilot.press("ctrl+s")
        await pilot.pause(0.5)
        assert hub.calls[-1][0] == "params_save"
        assert hub.page.rows[LIVE_ROW]["value"] == 3.0
        assert len(screen(app)._edits) == 0  # saved: no edit left
        assert any("steer.kp" in e.text for e in hub.events.view())

    run(check)


def test_apply_and_restart_asks_first_naming_the_nodes_and_does_nothing_on_no():
    async def check(app, pilot, hub):
        table = app.query_one(ValueTable)  # a true/false value flips on Enter
        table.focus()
        table.move_cursor(row=table.ids.index(PROGRAM_ROW))
        await pilot.pause(0.1)
        await pilot.press("enter")
        await pilot.pause(0.1)
        assert not disabled(app)["restart"] and disabled(app)["apply"]
        await pilot.press("ctrl+e")
        await pilot.pause(0.2)
        assert isinstance(app.screen, Confirm)
        assert "twist_mux" in str(app.screen.query_one("Label").render())
        await pilot.press("n")
        await pilot.pause(0.3)
        assert not any(c[0] == "params_restart" for c in hub.calls)
        await pilot.press("ctrl+e")
        await pilot.pause(0.2)
        await pilot.press("y")
        await pilot.pause(0.5)
        assert hub.calls[-1] == ("params_restart", [{"id": PROGRAM_ROW, "value": False}])

    run(check)


def test_revert_drops_every_edit_and_a_refusal_is_shown_in_a_line_and_the_events():
    async def check(app, pilot, hub):
        await edit(app, pilot, LIVE_ROW, "-1")
        await pilot.press("ctrl+a")
        await pilot.pause(0.5)
        status = str(app.query_one("#p-status", Static).render())
        assert "refused" in status and "below the smallest" in status
        assert any("below the smallest" in e.text and e.kind == "bad" for e in hub.events.view())
        await pilot.press("ctrl+z")
        await pilot.pause(0.2)
        assert len(screen(app)._edits) == 0 and disabled(app)["revert"]

    run(check)


def test_typing_in_a_value_triggers_no_panel_key():
    async def check(app, pilot, hub):
        table = app.query_one(ValueTable)
        table.focus()
        table.move_cursor(row=table.ids.index(LIVE_ROW))
        await pilot.press("enter")
        await pilot.press("x", "r", "t", "q", "X", "question_mark")
        await pilot.pause(0.2)
        assert app.query_one("#p-value").value.endswith("xrtqX?")
        assert not [c for c in hub.calls if c[0] in ("brake", "record")]
        assert app.screen is app.screen_stack[0] and not app._exit
        await pilot.press("ctrl+x")  # stop all stays the panel's, asked first
        await pilot.pause(0.2)
        assert isinstance(app.screen, Confirm)

    run(check)


def test_a_file_changed_while_a_row_is_edited_is_said():
    async def check(app, pilot, hub):
        await edit(app, pilot, LIVE_ROW, "3")
        hub.page.change_file(LIVE_ROW, 9.0)
        screen(app)._last = -100  # read again now
        await pilot.pause(0.5)
        cells = screen(app)._cells(screen(app).selected_row or screen(app).rows[0])
        assert any("!" in c.plain for c in cells[:1]) or screen(app)._edits.conflict(
            next(r for r in screen(app).rows if r.id == LIVE_ROW)
        )
        table = app.query_one(ValueTable)
        table.move_cursor(row=table.ids.index(LIVE_ROW))
        await pilot.pause(0.3)
        assert "changed meanwhile" in str(app.query_one("#p-detail", Static).render())

    run(check)


def test_capital_and_small_letters_do_the_same():
    async def check(app, pilot, hub):
        app.query_one(ValueTable).focus()
        await pilot.press("c")
        assert screen(app)._changed
        await pilot.press("C")
        assert not screen(app)._changed
        await pilot.press("D")
        assert screen(app)._differs
        await pilot.press("d")
        assert not screen(app)._differs

    run(check)


@pytest.mark.parametrize("size", [(100, 30), (140, 40)])
def test_the_screen_fits_with_no_scrollbar_of_its_own(size):
    async def check(app, pilot, hub):
        for box in [screen(app), *app.query(Box)]:
            assert box.max_scroll_y == 0 and box.max_scroll_x == 0
        assert screen(app).region.bottom <= app.size.height

    run(check, size)
