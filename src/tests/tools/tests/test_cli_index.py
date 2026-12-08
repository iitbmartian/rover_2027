"""The command index, the help built from it, and its copy in tools/README.md."""

from pathlib import Path

import pytest

from app.command_index import GROUPS, CommandIndex
from app.main import App

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]


@pytest.fixture
def index():
    return CommandIndex(App(REPO, "posix")._context(dry_run=True))


def output(capsys, *argv, platform="posix"):
    assert App(REPO, platform).run(list(argv)) == 0
    return capsys.readouterr().out


def test_every_command_has_a_group_and_a_description(index):
    for command in index.commands.values():
        assert command.group in GROUPS and command.description, command.name
    assert [group for group, _ in index.groups()] == list(GROUPS)
    assert "new" not in index.commands and "create" in index.commands


@pytest.mark.parametrize("argv", [[], ["help"], ["--help"], ["--dry-run"]])
@pytest.mark.parametrize("platform", ["posix", "nt"])
def test_the_grouped_index_is_printed_on_this_machine(capsys, index, argv, platform):
    assert output(capsys, *argv, platform=platform) == index.text() + "\n"


def test_the_index_lists_each_group_with_the_descriptions(index):
    text = index.text()
    for group in GROUPS:
        assert f"\n{group}:\n" in text
    for command in index.commands.values():
        assert all(description in text for _, description in command.forms)


def test_help_of_a_command_gives_its_usage_and_arguments(capsys):
    text = output(capsys, "help", "sim", platform="nt")
    assert "rover sim [world]" in text and "start the simulator" in text
    assert "--headless" in text and "in_jazzy" not in text


def test_help_of_a_passthrough_command_gives_its_forms(capsys):
    text = output(capsys, "help", "bag")
    assert "rover bag record" in text and "rover bag play" in text


def test_help_of_an_unknown_command_names_it():
    with pytest.raises(SystemExit, match="unknown command: nothing"):
        App(REPO, "posix").run(["help", "nothing"])


def test_the_readme_index_matches_the_command_index(index):
    readme = (REPO / "tools" / "README.md").read_text(encoding="utf-8")
    start, end = "<!-- commands -->\n", "<!-- /commands -->"
    assert readme.split(start)[1].split(end)[0].strip() == index.markdown().strip()
