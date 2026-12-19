"""The shell startup file that rover build and rover setup add their lines to."""

from pathlib import Path

import pytest

from app.main import App
from shell.startup_file import StartupFile

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]


@pytest.mark.parametrize(
    ("login_shell", "name"),
    [("/usr/bin/zsh", ".zshrc"), ("/bin/bash", ".bashrc"), ("", ".bashrc"), ("/bin/sh", ".bashrc")],
)
def test_zsh_gets_zshrc_and_every_other_shell_bashrc(tmp_path, login_shell, name):
    assert StartupFile(tmp_path, login_shell).path == tmp_path / name


def test_the_kind_names_the_setup_script_of_colcon(tmp_path):
    assert StartupFile(tmp_path, "/usr/bin/zsh").kind == "zsh"
    assert StartupFile(tmp_path, "/bin/bash").kind == "bash"


@pytest.mark.parametrize(
    "written",
    [
        "source {home}/rover_2027/install/setup.bash",
        "source ~/rover_2027/install/setup.bash",
        "source $HOME/rover_2027/install/setup.bash",
        ". ${{HOME}}/rover_2027/install/setup.bash",
    ],
)
def test_a_line_written_in_any_spelling_counts(tmp_path, written):
    (tmp_path / ".bashrc").write_text(written.format(home=tmp_path) + "\n")
    startup = StartupFile(tmp_path, "/bin/bash")
    assert startup.mentions(tmp_path / "rover_2027" / "install" / "setup.bash")


def test_a_missing_file_mentions_nothing(tmp_path):
    assert not StartupFile(tmp_path, "/bin/bash").mentions(tmp_path / "x")


def test_add_appends_the_line_and_keeps_what_was_there(tmp_path):
    (tmp_path / ".bashrc").write_text("alias ll='ls -l'\n")
    startup = StartupFile(tmp_path, "/bin/bash")
    startup.add("source /r/install/setup.bash")
    text = (tmp_path / ".bashrc").read_text()
    assert text.startswith("alias ll='ls -l'\n")
    assert text.rstrip().endswith("source /r/install/setup.bash")


@pytest.fixture
def home(tmp_path, monkeypatch):
    """A throwaway home with zsh as the login shell, outside CI."""
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("SHELL", "/usr/bin/zsh")
    monkeypatch.delenv("CI", raising=False)
    return tmp_path


def test_a_dry_build_names_the_line_and_writes_nothing(home, capsys):
    App(REPO, "posix").run(["--dry-run", "build"])
    assert f"source {REPO / 'install' / 'setup.zsh'}" in capsys.readouterr().out
    assert not (home / ".zshrc").exists()


def test_a_build_in_ci_leaves_the_startup_file_alone(home, monkeypatch, capsys):
    monkeypatch.setenv("CI", "true")
    App(REPO, "posix").run(["--dry-run", "build"])
    assert "setup.zsh" not in capsys.readouterr().out


def test_a_build_already_sourced_says_nothing_more(home, capsys):
    (home / ".zshrc").write_text(f"source {REPO / 'install' / 'setup.zsh'}\n")
    App(REPO, "posix").run(["--dry-run", "build"])
    assert "Added to" not in capsys.readouterr().out
