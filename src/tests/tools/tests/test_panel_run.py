"""The Run screen on Textual's test pilot with a FakeHub, and its plain classes on their own."""

import asyncio

import pytest

pytest.importorskip("textual")
pytest.importorskip("textual_plotext")

from textual.widgets import Input, Tabs  # noqa: E402

from panel.app import PanelApp  # noqa: E402
from panel.data.hub import FakeHub  # noqa: E402
from panel.data.run_data import FIRST, LogLines, LogPlace, LogTail, RunTree  # noqa: E402
from panel.data.snapshot import UP, ProcessView  # noqa: E402
from panel.screens.run import RunScreen  # noqa: E402
from panel.widgets.modals import Confirm  # noqa: E402
from panel.widgets.run_log import LogView  # noqa: E402
from panel.widgets.run_tree import RunTable  # noqa: E402

pytestmark = pytest.mark.unit


def run(check, tmp_path, size=(100, 30)):
    """Open the panel on the Run screen of a FakeHub (logs in tmp_path), then check()."""
    hub = FakeHub(log_dir=tmp_path)

    async def go():
        app = PanelApp(hub)
        async with app.run_test(size=size) as pilot:
            await pilot.pause(0.2)
            await pilot.press("f2")
            await pilot.pause(0.3)
            await check(app, pilot, hub)

    asyncio.run(go())
    return hub


def keys_of(app):
    return [r.key for r in app.query_one(RunTable).tree_rows]


def select(app, name):
    return app.query_one(RunScreen)._selected.startswith(name + "@")


async def goto(app, pilot, name):
    """Press down until the process is selected: the cursor walks through the nodes of a process."""
    for _ in range(30):
        if select(app, name) and app.query_one(RunTable).cursor_key.startswith("L|"):
            return
        await pilot.press("down")
        await pilot.pause(0.1)
    raise AssertionError(f"{name} not reached")


# -- plain classes -----------------------------------------------------------------------------
def process(name, computer="pi", nodes=()):
    return ProcessView(name, 0, UP, computer, nodes=nodes)


def test_the_tree_shows_the_nodes_of_the_selected_process_and_enter_flips_it():
    processes = (
        process("a", nodes=(("n1", True),)),
        process("b", nodes=(("n2", False), ("n3", True))),
    )
    tree = RunTree()
    assert [r.key for r in tree.rows(processes, "b@pi")] == [
        "L|a@pi",
        "L|b@pi",
        "N|b@pi|n2",
        "N|b@pi|n3",
    ]
    tree.flip("b@pi")
    assert [r.key for r in tree.rows(processes, "b@pi")] == ["L|a@pi", "L|b@pi"]
    tree.flip("a@pi")  # a process that is not selected opens by it
    assert "N|a@pi|n1" in [r.key for r in tree.rows(processes, "b@pi")]


def test_the_tail_reads_the_end_then_new_lines_and_copes_with_truncation(tmp_path):
    path = tmp_path / "x.log"
    path.write_text("one\ntwo\npart", encoding="utf-8")
    tail = LogTail()
    tail.open(path)
    first = tail.poll()
    assert first.reset and first.lines == ("one", "two")
    path.write_text("one\ntwo\npartial\nthree\n", encoding="utf-8")
    assert tail.poll().lines == ("partial", "three")
    assert tail.poll().lines == () and not tail.poll().reset
    path.write_text("new\n", encoding="utf-8")  # truncated and written again
    again = tail.poll()
    assert again.reset and again.lines == ("new",)


def test_a_big_log_is_read_from_its_end_from_a_whole_line(tmp_path):
    path = tmp_path / "big.log"
    path.write_text("".join(f"line {n:06d}\n" for n in range(FIRST // 5)), encoding="utf-8")
    tail = LogTail()
    tail.open(path)
    lines = tail.poll().lines
    assert lines[-1] == f"line {FIRST // 5 - 1:06d}" and all(x.startswith("line ") for x in lines)
    assert len(lines) < FIRST // 5


def test_the_filter_keeps_the_lines_with_the_words_whatever_the_case():
    from panel.data.run_data import LogChange

    lines = LogLines()
    assert lines.apply(LogChange(True, ("a ok", "b ERROR"))) == ["a ok", "b ERROR"]
    lines.set_filter("error")
    assert lines.shown() == ["b ERROR"] and lines.total == 2
    assert lines.apply(LogChange(False, ("c error", "d ok"))) == ["c error"]


def test_a_process_on_another_computer_names_the_command():
    here, there = process("boards", "laptop"), process("loops", "nuc")
    assert not LogPlace.elsewhere(here, "laptop") and LogPlace.elsewhere(there, "laptop")
    assert not LogPlace.elsewhere(process("health", "pi,laptop"), "laptop")
    assert LogPlace.note(there) == "log on nuc: rover logs loops"


# -- the screen --------------------------------------------------------------------------------
def test_selecting_a_process_shows_its_nodes_and_its_log(tmp_path):
    (tmp_path / "teleop.log").write_text("[INFO] teleop hello\n", encoding="utf-8")

    async def check(app, pilot, hub):
        assert select(app, "can")
        await goto(app, pilot, "boards")
        assert "N|boards@pi|fl_board" in keys_of(app)
        assert not any(k.startswith("N|can") for k in keys_of(app))
        await goto(app, pilot, "teleop")  # the one process that runs on this computer
        assert "N|teleop@laptop|joy_node" in keys_of(app)
        assert app.query_one(LogView).shown == ["[INFO] teleop hello"]
        assert app.query_one("#run-log").border_title == "Log: teleop"

    run(check, tmp_path)


def test_a_process_on_another_computer_says_where_its_log_is(tmp_path):
    async def check(app, pilot, hub):
        await goto(app, pilot, "loops")  # it runs on the nuc, the panel on the laptop
        note = app.query_one("#run-note")
        assert note.display and "log on nuc: rover logs loops" in str(note.render())

    run(check, tmp_path)


def test_u_calls_the_hub_and_d_and_e_only_after_yes_and_capitals_do_the_same(tmp_path):
    async def check(app, pilot, hub):
        await goto(app, pilot, "drive")
        await pilot.press("u")
        await pilot.press("U")
        assert hub.calls == [("up", "drive"), ("up", "drive")]
        hub.calls.clear()
        await pilot.press("d")
        await pilot.pause(0.1)
        assert isinstance(app.screen, Confirm) and hub.calls == []
        await pilot.press("n")
        await pilot.pause(0.1)
        assert hub.calls == []
        await pilot.press("D", "y")
        await pilot.pause(0.1)
        assert hub.calls == [("down", "drive")]
        await pilot.press("E", "n")
        await pilot.pause(0.1)
        await pilot.press("e", "y")
        await pilot.pause(0.1)
        assert hub.calls == [("down", "drive"), ("restart", "drive")]

    run(check, tmp_path)


def test_f_and_b_ask_for_the_sets_here_too(tmp_path):
    async def check(app, pilot, hub):
        await pilot.press("F", "y")
        await pilot.pause(0.1)
        app.query_one(Tabs).focus()
        await pilot.press("b", "y")
        await pilot.pause(0.1)
        assert hub.calls == [("set", "full"), ("set", "bench")]

    run(check, tmp_path)


def test_keys_pressed_during_a_question_do_not_reach_the_screen(tmp_path):
    async def check(app, pilot, hub):
        await pilot.press("d")
        await pilot.pause(0.1)
        await pilot.press("u", "e", "l")
        await pilot.pause(0.1)
        assert hub.calls == []

    run(check, tmp_path)


def test_r_still_records_and_the_other_common_keys_work_here(tmp_path):
    async def check(app, pilot, hub):
        await pilot.press("r")
        await pilot.press("X")
        await pilot.pause(0.25)
        assert ("record", True) in hub.calls and ("brake", False) in hub.calls

    run(check, tmp_path)


def test_following_appends_new_lines_and_l_pauses_the_scroll(tmp_path):
    log = tmp_path / "teleop.log"
    log.write_text("first\n", encoding="utf-8")

    async def check(app, pilot, hub):
        await goto(app, pilot, "teleop")
        view = app.query_one(LogView)
        assert view.shown == ["first"]
        with log.open("a", encoding="utf-8") as out:
            out.write("second\n")
        await pilot.pause(0.35)
        assert view.shown == ["first", "second"]
        await pilot.press("l")
        assert view.following is False
        with log.open("a", encoding="utf-8") as out:
            out.write("third\n")
        await pilot.pause(0.35)
        assert view.shown[-1] == "third"
        await pilot.press("L")
        assert view.following is True
        log.write_text("fresh\n", encoding="utf-8")  # truncated
        await pilot.pause(0.35)
        assert view.shown == ["fresh"]

    run(check, tmp_path)


def test_the_filter_hides_lines_and_typing_in_it_does_not_press_keys(tmp_path):
    (tmp_path / "teleop.log").write_text("ok one\nERROR two\nok three\n", encoding="utf-8")

    async def check(app, pilot, hub):
        await goto(app, pilot, "teleop")
        view = app.query_one(LogView)
        await pilot.press("slash")
        await pilot.pause(0.1)
        assert isinstance(app.focused, Input)
        await pilot.press("e", "r", "r", "x", "u", "d", "l")  # letters of keys: only typed
        await pilot.pause(0.1)
        assert hub.calls == [] and app.query_one(Input).value == "errxudl"
        for _ in range(4):
            await pilot.press("backspace")
        await pilot.pause(0.1)
        assert view.shown == ["ERROR two"]
        await pilot.press("enter")
        await pilot.pause(0.1)
        assert isinstance(app.focused, RunTable)
        await pilot.press("slash", "escape")
        await pilot.pause(0.1)
        assert view.shown == ["ok one", "ERROR two", "ok three"]

    run(check, tmp_path)


def test_the_keys_work_with_the_focus_on_the_tab_bar(tmp_path):
    async def check(app, pilot, hub):
        app.query_one(Tabs).focus()
        await pilot.pause(0.05)
        await pilot.press("u")
        assert hub.calls == [("up", "can")]
        await pilot.press("D", "y")
        await pilot.pause(0.1)
        assert hub.calls == [("up", "can"), ("down", "can")]
        await pilot.press("enter")
        await pilot.pause(0.1)
        assert not any(k.startswith("N|can") for k in keys_of(app))

    run(check, tmp_path)


def test_enter_on_the_table_folds_the_nodes(tmp_path):
    async def check(app, pilot, hub):
        await goto(app, pilot, "boards")
        assert "N|boards@pi|fl_board" in keys_of(app)
        await pilot.press("enter")
        await pilot.pause(0.2)
        assert "N|boards@pi|fl_board" not in keys_of(app)
        assert select(app, "boards") and hub.calls == []

    run(check, tmp_path)


@pytest.mark.parametrize("size", [(100, 30), (140, 40)])
def test_the_screen_fits_without_scrollbars_on_the_screen(tmp_path, size):
    async def check(app, pilot, hub):
        screen = app.query_one(RunScreen)
        assert screen.region.right <= size[0] and screen.region.bottom <= size[1]
        for box in screen.query("Box"):
            assert box.region.right <= size[0] and box.region.bottom <= size[1]
        assert not screen.show_vertical_scrollbar and not screen.show_horizontal_scrollbar
        assert not app.query_one(RunTable).show_horizontal_scrollbar

    run(check, tmp_path, size)
