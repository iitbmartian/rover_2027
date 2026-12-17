"""The rich output, the rich help and the menu, without a terminal."""

from pathlib import Path

import pytest
from rich.console import Console
from rich.text import Text

from app.command_index import CommandIndex
from app.errors import ErrorReport, RoverParser
from app.help_layout import ORDER, HelpLayout
from app.main import App
from app.menu import BACKSPACE, DOWN_KEY, ENTER, ESCAPE, QUIT, Menu
from app.output import (
    DONE,
    DOWN,
    FAILED,
    PARTLY,
    STARTING,
    UP,
    WAITING,
    LevelRow,
    PlainOutput,
    make_output,
)
from app.rich_help import RichHelp
from app.rich_output import ProgressTable, RichOutput
from app.theme import Theme
from shell.echo import Echo

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]


@pytest.fixture(params=[100, 60], ids=["wide", "narrow"])
def console(request):
    return Console(record=True, width=request.param, force_terminal=True)


@pytest.fixture
def wide():
    return Console(record=True, width=100, force_terminal=True)


@pytest.fixture
def index():
    return CommandIndex(App(REPO, "posix")._context(dry_run=True))


class Keys:
    def __init__(self, *keys):
        self._keys = iter(keys)

    def read(self):
        return next(self._keys)


def lines_of(console):
    return [line.rstrip() for line in console.export_text().splitlines()]


def after(lines, needle):
    """The first non-blank line below the first line that holds needle."""
    start = next(i for i, line in enumerate(lines) if needle in line)
    return next(line for line in lines[start + 1 :] if line.strip())


ROWS = [
    LevelRow("can", 0, UP, "pi", "2 of 2", "3 min", (("can_bus", True),)),
    LevelRow("boards", 1, UP, "pi", "6 of 6", "3 min"),
    LevelRow("loops", 2, PARTLY, "nuc", "swerve_kinematics missing", "", (("odom", False),)),
    LevelRow("drive", 3, DOWN, "nuc"),
    LevelRow("arm", 2, WAITING, "nuc", "waits for loops"),
    LevelRow("health", 0, DOWN, "pi"),
]


def test_plain_is_chosen_when_asked_or_not_on_a_terminal():
    assert isinstance(make_output(plain=True), PlainOutput)
    assert isinstance(make_output(), PlainOutput)  # pytest has no terminal


def test_plain_progress_prints_each_step(capsys):
    with PlainOutput().progress(["can"]) as progress:
        progress.set("can", DONE, "up")
        assert progress.command("can", "ros2 launch x") is False
    assert "can" in capsys.readouterr().out


def test_the_help_keeps_the_brackets_of_optional_arguments(console, index):
    RichHelp(index, console).index()
    text = console.export_text()
    for usage in ("build [package ...]", "sim [world]", "can doctor", "logs <level> [-f]"):
        assert usage in text
    RichHelp(index, console).command(index.commands["up"])
    assert "[user@pi]" in console.export_text()


def test_the_help_page_of_a_command_keeps_the_brackets_of_choices(wide, index):
    RichHelp(index, wide).command(index.commands["up"])
    RichHelp(index, wide).command(index.commands["can"])
    text = wide.export_text()
    assert "--sim [gazebo|unity]" in text and "[--sim [gazebo|unity]]" in text
    assert "can start|stop|restart|status [board ...] [--bus <bus>]" in text


def test_the_groups_come_in_the_order_of_the_layout(wide, index):
    RichHelp(index, wide).index()
    lines = lines_of(wide)
    places = [lines.index(title) for title in ORDER]
    assert places == sorted(places)
    assert lines[places[-1]] == ORDER[-1] and "use rover up" in "\n".join(lines[places[-1] :])


def test_every_form_of_every_command_has_a_place(index):
    shown = {(row.command, row.usage) for row in HelpLayout(index).rows()}
    names = {command for command, _ in shown}
    assert names >= set(index.commands)


def test_each_form_has_its_own_examples(wide, index):
    RichHelp(index, wide).index()
    lines = lines_of(wide)
    assert after(lines, "up <level ...> [name=value] [--here]").strip() == "$ rover up drive"
    assert after(lines, "bag record [topic ...]").strip() == "$ rover bag record /odom /cmd_vel"
    assert after(lines, "bag play <bag>").strip().startswith("$ rover bag play")
    assert after(lines, "can doctor").strip() == "$ rover can doctor"


def test_the_page_of_a_command_puts_examples_under_their_form(wide, index):
    RichHelp(index, wide).command(index.commands["up"])
    text = wide.export_text()
    dashboard, levels = text.index("[user@pi]"), text.index("<level ...>")
    assert dashboard < text.index("$ rover up pi@192.168.1.5") < levels
    assert levels < text.index("$ rover up drive --sim gazebo")
    assert "Arguments" in text and "see also" in text and "rover down" in text


def test_the_argument_table_has_name_help_and_default(wide, index):
    RichHelp(index, wide).command(index.commands["status"])
    lines = [line for line in lines_of(wide) if "--watch" in line and "look again" in line]
    assert lines and lines[0].strip("│ ").split()[-1] == "off"


def test_the_help_has_three_hints_and_the_header(wide, index):
    header = Text("rover · main · laptop · ROS domain 10")
    RichHelp(index, wide, header).index()
    text = wide.export_text()
    assert text.startswith("rover · main · laptop · ROS domain 10")
    for hint in ("rover <command> --help", "the menu", "rover --dry-run <command>"):
        assert hint in text


def test_the_status_is_a_table_with_guides_and_a_summary(console):
    RichOutput(console).tree("rover", ROWS)
    text = console.export_text()
    for word in ("├", "└", "can", "boards", "◐ partly up", "○ down", "· waiting"):
        assert word in text
    assert "2 up · 1 partly up · 1 waiting · 2 down" in text


def test_the_status_says_what_to_start_next(wide):
    RichOutput(wide).tree("rover", ROWS)
    assert "start them: rover up drive arm health" in wide.export_text()
    again = Console(record=True, width=100, force_terminal=True)
    RichOutput(again).tree("rover", [LevelRow("can", 0, UP, "pi")], simulator="gazebo")
    assert "start them" not in again.export_text()
    RichOutput(again).tree("rover", [LevelRow("can", 0, DOWN, "pi")], simulator="gazebo")
    assert "start them: rover up can --sim gazebo" in again.export_text()


def test_verbose_status_lists_the_nodes_and_marks_the_missing_ones(wide):
    RichOutput(wide).tree("rover", ROWS, verbose=True)
    text = wide.export_text()
    assert "● can_bus" in text and "○ odom" in text and "missing" in text


def test_the_status_header_replaces_the_title(wide):
    header = Text("rover · main · pi · ROS domain 10")
    RichOutput(wide, header).tree("Rover  pi  domain 10", ROWS)
    text = wide.export_text()
    assert "rover · main · pi" in text and "Rover  pi" not in text


def test_brackets_in_names_and_messages_are_not_markup(wide):
    out = RichOutput(wide)
    out.line("see [bold]this[/bold] and [x]")
    out.step("a", DONE, "[red]kept[/red]")
    out.error("[b]title[/b]", ["a [link] here"], fix="rover build [pkg]")
    text = wide.export_text()
    for kept in ("[bold]this[/bold] and [x]", "[red]kept[/red]", "[b]title[/b]", "[link]", "[pkg]"):
        assert kept in text


def test_the_error_is_one_panel_with_the_reason_the_fix_and_the_log(wide, tmp_path):
    log = tmp_path / "boards.log"
    log.write_text("".join(f"line {n}\n" for n in range(1, 16)))
    RichOutput(wide).error("boards did not start", ["no answer"], "rover logs boards", str(log))
    text = wide.export_text()
    assert "╭" in text and "✗ boards did not start" in text and "no answer" in text
    assert "fix: rover logs boards" in text and f"log: {log}" in text
    assert "line 15" in text and "line 6" in text and "line 5\n" not in text


def test_a_long_title_moves_into_the_panel(tmp_path):
    narrow = Console(record=True, width=40, force_terminal=True)
    title = "the title of this error is much longer than the border"
    RichOutput(narrow).error(title, fix="rover help")
    assert "the title of this error" in narrow.export_text()


def test_an_unknown_command_gets_a_suggestion(wide):
    ErrorReport(wide).unknown("bild", ["setup", "build", "test"])
    text = wide.export_text()
    assert "✗ unknown command: bild" in text and "did you mean: rover build" in text
    assert "fix: rover help" in text


def test_the_parser_shows_a_bad_command_and_a_bad_argument_as_a_panel(monkeypatch, capsys):
    monkeypatch.setattr(ErrorReport, "wanted", staticmethod(lambda: True))
    with pytest.raises(SystemExit) as stop:
        App(REPO, "posix").run(["bild"])
    assert stop.value.code == 2
    err = capsys.readouterr().err
    assert "unknown command: bild" in err and "did you mean: rover build" in err
    with pytest.raises(SystemExit):
        App(REPO, "posix").run(["restart"])
    err = capsys.readouterr().err
    assert "arguments are required" in err and "fix: rover help restart" in err


def test_the_parser_keeps_the_argparse_message_without_rich(monkeypatch, capsys):
    monkeypatch.setattr(ErrorReport, "wanted", staticmethod(lambda: False))
    with pytest.raises(SystemExit):
        App(REPO, "posix").run(["bild"])
    assert "invalid choice: 'bild'" in capsys.readouterr().err
    assert issubclass(RoverParser, __import__("argparse").ArgumentParser)


def test_a_command_that_exits_with_a_message_becomes_a_panel(wide):
    ErrorReport(wide).message("build first: rover build")
    text = wide.export_text()
    assert "✗ build first" in text and "fix: rover build" in text


def test_rich_progress_shows_every_name_with_its_mark_and_note(wide):
    with RichOutput(wide).progress(["can", "boards"]) as progress:
        progress.set("can", STARTING, "starting")
        progress.set("can", DONE, "up", 3.1)
        progress.set("boards", FAILED, "no answer")
    text = wide.export_text()
    assert "✓" in text and "✗" in text and "3.1 s" in text and "no answer" in text


def test_a_dry_run_command_shows_dim_under_its_level(wide):
    with RichOutput(wide).progress(["can", "boards"]) as progress:
        assert progress.command("can", "ros2 launch rover_can_bus can.launch.py") is True
        progress.set("can", DONE, "dry run")
    lines = lines_of(wide)
    row = max(i for i, line in enumerate(lines) if "can" in line and "dry run" in line)
    assert "$ ros2 launch rover_can_bus can.launch.py" in lines[row + 1]


def test_the_result_line_says_what_happened(wide):
    out = RichOutput(wide)
    out.result(True, "drive is up in 6.2 s")
    out.result(False, "drive did not come up")
    text = wide.export_text()
    assert "✓ drive is up in 6.2 s" in text and "✗ drive did not come up" in text


def test_the_watch_redraws_in_place_and_stops_cleanly(wide):
    out = RichOutput(wide)
    with out.watching():
        out.tree("rover", ROWS)
        out.tree("rover", ROWS)
    assert wide.export_text().count("updated") >= 1


def test_no_colour_is_respected(monkeypatch):
    monkeypatch.setenv("NO_COLOR", "1")
    assert Theme.console().no_color is True


def test_a_usage_is_styled_without_changing_its_words():
    text = Theme.usage("up <level ...> [name=value] [--sim [gazebo|unity]] [--here]")
    assert text.plain == "up <level ...> [name=value] [--sim [gazebo|unity]] [--here]"
    spans = {text.plain[s.start : s.end]: str(s.style) for s in text.spans}
    assert spans["up"] == Theme.NAME and spans["--sim"] == Theme.OPTION
    assert spans["<level ...>"] == Theme.PLACEHOLDER


def test_a_long_command_ends_with_a_tick_or_a_cross_and_the_seconds(monkeypatch):
    monkeypatch.setenv("NO_COLOR", "1")
    assert Echo.finish(0, 12.34) == "✓ done in 12.3 s"
    assert Echo.finish(2, 1.0) == "✗ failed (exit 2) after 1.0 s"
    assert Echo.command("colcon build") == "$ colcon build"  # no terminal here


def test_examples_come_from_the_docstring_for_a_command_with_one_form(index):
    assert index.commands["bag"].examples == ("rover bag record /odom /cmd_vel",)
    stack = index.commands["stack"].entries[0]
    assert stack.examples == (
        "rover stack start input=none",
        "rover stack start boards",
        "rover stack joy",
    )
    up = index.commands["up"].entries
    assert "rover up pi@192.168.1.5" in up[0].examples and "rover up drive" in up[1].examples


def test_the_menu_moves_with_the_arrow_keys_and_runs_the_choice(wide, index, monkeypatch):
    ran = []
    monkeypatch.setattr("app.menu.Prompt.ask", lambda *a, **k: "--headless")
    menu = Menu(index, lambda words: ran.append(words) or 7, Keys(DOWN_KEY, ENTER), wide)
    first, second = menu.visible[:2]
    assert menu.run() == 7
    assert ran == [[*second.words, "--headless"]] and first != second


def test_the_menu_jumps_to_a_number_and_quits(wide, index):
    menu = Menu(index, lambda words: 1 / 0, Keys("2", QUIT), wide)
    assert menu.run() == 0
    assert menu._at == 1


def test_the_menu_filters_by_typing_after_a_slash(wide, index, monkeypatch):
    ran = []
    monkeypatch.setattr("app.menu.Prompt.ask", lambda *a, **k: "")
    keys = Keys("/", "d", "o", "c", "t", "x", BACKSPACE, ENTER)
    menu = Menu(index, lambda words: ran.append(words) or 0, keys, wide)
    assert menu.run() == 0
    assert ran == [["can", "doctor"]]
    assert [a.usage for a in menu.visible] == ["can doctor"]


def test_escape_clears_the_filter_then_quits_and_q_is_a_letter_while_typing(wide, index):
    menu = Menu(index, None, Keys("/", "q", ESCAPE, ESCAPE), wide)
    assert menu.run() == 0
    assert menu._filter == "" and not menu._typing
    assert len(menu.visible) == len(menu._actions)


def test_the_menu_screen_has_the_status_the_detail_the_examples_and_the_hint(wide, index):
    header = Text("rover · main · pi · ROS domain 10")
    # the first row is the dashboard; one down is `up <level ...>`
    keys = Keys(DOWN_KEY, QUIT)
    menu = Menu(index, None, keys, wide, status=lambda: ("levels", ROWS), header=header)
    assert menu.run() == 0
    text = wide.export_text()
    assert "rover · main · pi" in text and "├── can" in text and "start levels" in text
    assert "$ rover up drive" in text and "↑↓ move · Enter run · / filter · q quit" in text


def test_the_menu_list_stays_inside_a_short_terminal(index):
    short = Console(record=True, width=100, height=20, force_terminal=True)
    menu = Menu(index, None, Keys(*([DOWN_KEY] * 30), QUIT), short)
    assert menu.run() == 0
    last = [line for line in short.export_text().split("rover")[-1].splitlines() if line.strip()]
    assert len(last) <= 20


def test_the_menu_status_is_read_once(wide, index):
    reads = []
    menu = Menu(index, None, Keys(DOWN_KEY, QUIT), wide, status=lambda: reads.append(1))
    menu.run()
    assert reads == [1]


def test_the_seconds_of_a_level_that_starts_keep_counting(wide):
    now = [10.0]
    table = ProgressTable(["can"], clock=lambda: now[0])
    table.set("can", STARTING, "starting")
    now[0] = 12.5
    wide.print(table)
    text = wide.export_text()
    assert "2.5 s" in text and "starting" in text


def test_a_dry_run_result_says_nothing_was_done(wide):
    out = RichOutput(wide)
    out.dry_run = True
    out.result(True, "drive is up in 0.0 s")
    assert "dry run: nothing was started or stopped" in wide.export_text()


def test_an_arrow_from_a_terminal_is_an_arrow_and_not_escape():
    import os
    import pty

    from app.menu import DOWN_KEY as DOWN
    from app.menu import ESCAPE, UP_KEY, KeyReader

    leader, follower = pty.openpty()
    try:
        import termios
        import tty

        tty.setraw(follower, termios.TCSANOW)  # raw before typing, as a key press arrives
        reader = KeyReader(follower)
        os.write(leader, b"\x1b[A\x1b[B\x1bOB")
        assert [reader.read(), reader.read(), reader.read()] == [UP_KEY, DOWN, DOWN]
        os.write(leader, b"\x1b")
        assert reader.read() == ESCAPE
        os.write(leader, b"q")
        assert reader.read() == "q"
    finally:
        os.close(leader)
        os.close(follower)
