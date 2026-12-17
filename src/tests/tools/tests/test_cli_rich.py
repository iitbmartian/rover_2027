"""The rich output, the rich help and the menu, without a terminal."""

from pathlib import Path

import pytest
from rich.console import Console

from app.command_index import CommandIndex
from app.main import App
from app.menu import DOWN_KEY, ENTER, QUIT, Menu
from app.output import DONE, FAILED, UP, LevelRow, PlainOutput, make_output
from app.rich_help import RichHelp
from app.rich_output import RichOutput

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]


@pytest.fixture
def console():
    return Console(record=True, width=100)


@pytest.fixture
def index():
    return CommandIndex(App(REPO, "posix")._context(dry_run=True))


class Keys:
    def __init__(self, *keys):
        self._keys = iter(keys)

    def read(self):
        return next(self._keys)


def test_plain_is_chosen_when_asked_or_not_on_a_terminal():
    assert isinstance(make_output(plain=True), PlainOutput)
    assert isinstance(make_output(), PlainOutput)  # pytest has no terminal


def test_plain_progress_prints_each_step(capsys):
    with PlainOutput().progress(["can"]) as progress:
        progress.set("can", DONE, "up")
    assert "can" in capsys.readouterr().out


def test_rich_output_renders_a_tree_a_step_and_an_error(console):
    out = RichOutput(console)
    rows = [
        LevelRow("can", 0, UP, "pi", "2 of 2", "3 min", (("can_bus", True),)),
        LevelRow("boards", 1, "down", "pi", "waits for can"),
    ]
    out.tree("rover", rows, verbose=True)
    out.step("boards", DONE, "6 of 6 boards answer", 3.1)
    out.error("boards failed", ["no answer from wrist"], fix="rover up can", log="/tmp/b.log")
    text = console.export_text()
    for word in ("rover", "● can", "can_bus", "○ boards", "✓ boards", "3.1 s", "✗ boards failed"):
        assert word in text
    assert "check: rover up can" in text and "log: /tmp/b.log" in text


def test_rich_progress_shows_every_name(console):
    with RichOutput(console).progress(["can", "boards"]) as progress:
        progress.set("can", DONE, "up")
        progress.set("boards", FAILED, "no answer")
    text = console.export_text()
    assert "✓ can" in text and "✗ boards" in text


def test_rich_help_has_a_panel_per_group_with_examples(console, index):
    RichHelp(index, console).index()
    text = console.export_text()
    for group, _ in index.groups():
        assert group in text
    assert "e.g. rover create controls rover_arm --type library" in text
    RichHelp(index, console).command(index.commands["sim"])
    assert "rover sim" in console.export_text()


def test_examples_come_from_the_docstring(index):
    assert index.commands["bag"].examples == ("rover bag record /odom /cmd_vel",)


def test_the_menu_moves_with_the_arrow_keys_and_runs_the_choice(console, index, monkeypatch):
    ran = []
    monkeypatch.setattr("app.menu.Prompt.ask", lambda *a, **k: "--headless")
    menu = Menu(index, lambda words: ran.append(words) or 7, Keys(DOWN_KEY, ENTER), console)
    first, second = menu._actions[:2]
    assert menu.run() == 7
    assert ran == [[*second.words, "--headless"]] and first != second


def test_the_menu_jumps_to_a_number_and_quits(console, index):
    menu = Menu(index, lambda words: 1 / 0, Keys("2", QUIT), console)
    assert menu.run() == 0
    assert menu._at == 1


def test_the_menu_shows_the_status_when_there_is_one(console, index):
    rows = [LevelRow("can", 0, UP, "pi")]
    Menu(index, None, Keys(QUIT), console, status=lambda: ("levels", rows)).run()
    text = console.export_text()
    assert "levels" in text and "● can" in text and "rover" in text
