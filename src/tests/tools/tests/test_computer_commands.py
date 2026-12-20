"""rover run, copy and sync: the command lines, and that sync asks before it replaces files."""

import shlex
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from app.main import App
from commands.robot import computer
from connect.profiles import Profiles
from stack.own_file import Own

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools" / "pi"))
import sync  # noqa: E402

pytestmark = pytest.mark.unit


@pytest.fixture
def dry(tmp_path, monkeypatch, capsys):
    """(exit code, output) of a dry run on a laptop that knows the Pi."""
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.delenv("PI", raising=False)
    Profiles.of(REPO).save(Own("laptop", "10.0.0", {"pi": {"user": "me", "checkout": "~/r"}}))

    def run(*argv):
        try:
            code = App(REPO, "posix").run(["--dry-run", *argv])
        except SystemExit as stop:
            code = stop.code
        return code, capsys.readouterr().out.strip()

    return run


# -- run and copy ------------------------------------------------------------------------------
def test_run_keeps_the_words_and_runs_in_the_folder(dry):
    code, text = dry("run", "pi", "--", "grep", "-r", "a b", ".")
    assert code == 0 and text.endswith("me@10.0.0.101 cd ~/r && grep -r 'a b' .")


def test_run_gives_one_text_to_the_shell_there(dry):
    assert dry("run", "pi", "--", "ls ~/bags | tail")[1].endswith("cd ~/r && ls ~/bags | tail")


@pytest.mark.parametrize("words", [[], ["pi"], ["pi", "--"], ["--", "ls"]])
def test_run_without_a_command_or_a_computer_is_refused(dry, words):
    code, text = dry("run", *words)
    assert code == 1 and "rover run pi -- <command>" in text


def test_copy_takes_the_computer_from_either_end(dry):
    assert dry("copy", "pi:bags/a b", "./x")[1].endswith("-- me@10.0.0.101:bags/a b ./x")
    assert dry("copy", "x.txt", "pi:")[1].endswith("-- x.txt me@10.0.0.101:")


@pytest.mark.parametrize("ends", [("a", "b"), ("pi:a", "pi:b")])
def test_copy_needs_one_end_there_and_one_here(dry, ends):
    code, text = dry("copy", *ends)
    assert code == 1 and "one end is there" in text


@pytest.mark.parametrize(
    "words",
    [["run", "jetson", "--", "ls"], ["copy", "jetson:a", "b"], ["sync", "jetson", "--direct"]],
)
def test_a_computer_without_an_address_is_refused(dry, words):
    code, text = dry(*words)
    assert code == 1 and "jetson has no address" in text


def test_sync_goes_over_the_primary(dry):
    code, text = dry("sync")
    assert code == 0 and "sync with 10.0.0.103, which hands on to pi, jetson" in text
    code, text = dry("sync", "pi")
    assert code == 1 and "pi takes its code from nuc" in text


def test_a_direct_sync_runs_the_script_for_the_computer(dry):
    code, text = dry("sync", "pi", "--direct", "-n", "--no-build")
    assert code == 0 and text.endswith("tools/pi/sync.py --computer pi -n --no-build")


# -- sync --------------------------------------------------------------------------------------
class FakePi:
    """Stands in for rsync and the look at the folder there."""

    def __init__(
        self, monkeypatch, holds=sync.OURS, changes=(("changed", "README.md"),), running=()
    ):
        self.copied = False
        monkeypatch.setattr(sync, "running_from", lambda *a: list(running))
        monkeypatch.setattr(sync, "folder_holds", lambda *a: holds)
        self.changes = list(changes)
        monkeypatch.setattr(sync, "rsync", self.rsync)

    def rsync(self, target, folder, dry_run):
        self.copied = self.copied or not dry_run
        return self.changes

    def run(self, monkeypatch, *options, answer=None):
        def ask(question):
            if answer is None:
                raise EOFError
            return answer

        monkeypatch.setattr(sync, "agreed", lambda c, f, real=sync.agreed: real(c, f, ask))
        monkeypatch.setattr(sys, "argv", ["sync.py", "--no-build", *options])
        try:
            sync.main()
        except SystemExit as stop:
            return stop.code
        return 0


@pytest.mark.parametrize(
    ("options", "answer", "copied"),
    [
        ([], "y", True),
        ([], "", False),
        ([], None, False),  # no terminal
        (["--yes"], None, True),
        (["-n"], "y", False),
    ],
)
def test_sync_copies_only_after_a_yes(dry, monkeypatch, options, answer, copied):
    pi = FakePi(monkeypatch)
    pi.run(monkeypatch, *options, answer=answer)
    assert pi.copied is copied


def test_a_failed_build_is_a_failure_and_a_folder_with_a_space_is_found(dry, monkeypatch):
    FakePi(monkeypatch)
    asked = []

    def run(command):
        asked.append(command[-1])
        return SimpleNamespace(returncode=2)

    monkeypatch.setattr(sync.subprocess, "run", run)
    monkeypatch.setattr(sys, "argv", ["sync.py", "--yes", "--all", "--dir", "~/my rover"])
    with pytest.raises(SystemExit) as stop:
        sync.main()
    (script,) = shlex.split(asked[0])[2:]
    assert stop.value.code == 2
    assert script.startswith("set -o pipefail; cd ~/'my rover' && ")


def test_sync_is_refused_while_the_rover_runs_there_unless_forced(dry, monkeypatch, capsys):
    pi = FakePi(monkeypatch, running=["fr_board"])
    assert "rover down" in pi.run(monkeypatch, "--yes") and not pi.copied
    assert "fr_board" in capsys.readouterr().out
    assert pi.run(monkeypatch, "-n") == 0 and not pi.copied  # a preview only says it
    assert pi.run(monkeypatch, "--yes", "--force") == 0 and pi.copied


def test_the_programs_of_the_folder_are_found_and_no_others(monkeypatch, tmp_path):
    """The script itself, run by a shell here instead of over SSH."""
    for name in ("my rover", "other"):
        program = tmp_path / name / "install" / "a" / "lib" / "a" / f"node_{name[0]}"
        program.parent.mkdir(parents=True)
        program.write_text("import time\ntime.sleep(60)\n")
    real = subprocess.run
    monkeypatch.setattr(
        sync.subprocess, "run", lambda c, **k: real(["bash", "-c", c[-1]], **k, check=False)
    )
    folder = tmp_path / "my rover"
    assert sync.running_from("me@x", str(folder)) == []
    sleeper = "import time; time.sleep(60)"
    started = [
        subprocess.Popen([sys.executable, next((tmp_path / name).rglob("node_*"))])
        for name in ("my rover", "other")
    ]
    started += [
        subprocess.Popen(
            [sys.executable, "-c", sleeper, "ros2", "launch", "pkg", "x.py"], cwd=where
        )
        for where in (folder, tmp_path / "other")
    ]
    try:
        assert sync.running_from("me@x", str(folder)) == ["launch pkg x.py", "node_m"]
    finally:
        for process in started:
            process.kill()
            process.wait()
    assert sync.running_from("me@x", str(tmp_path / "missing")) == []


def test_a_first_copy_replaces_nothing_and_does_not_ask(dry, monkeypatch):
    pi = FakePi(monkeypatch, sync.NO_SUCH, [("new", "README.md")])
    assert pi.run(monkeypatch) == 0 and pi.copied


def test_a_folder_with_something_else_is_refused_even_with_yes(dry, monkeypatch):
    pi = FakePi(monkeypatch, sync.OTHER)
    assert "something else" in pi.run(monkeypatch, "--yes") and not pi.copied


@pytest.mark.parametrize("folder", ["~", "~/", "/", "."])
def test_a_folder_that_is_not_its_own_is_refused(dry, monkeypatch, folder):
    pi = FakePi(monkeypatch)
    assert "no folder of its own" in pi.run(monkeypatch, "--yes", "--dir", folder)
    assert not pi.copied


def test_the_question_says_how_many_files_are_replaced_and_deleted():
    asked = []
    changes = [("new", "a"), ("changed", "b"), ("changed", "c"), ("deleted", "d")]
    assert sync.agreed(changes, "~/r", lambda q: asked.append(q) or "Y")
    assert "1 new" in asked[0] and "replace 2" in asked[0] and "delete 1" in asked[0]


# -- reboot and shutdown -----------------------------------------------------------------------
@pytest.fixture
def power(dry, monkeypatch, capsys):
    """Run reboot or shutdown with what runs there, the answer and the exit code of ssh."""

    def run(*argv, running=(), answer="y", code=255):
        sent = []
        monkeypatch.setattr(computer, "running_from", lambda target, folder: list(running))
        monkeypatch.setattr("builtins.input", lambda question: answer)
        monkeypatch.setattr(
            "shell.host.Shell.run", lambda self, words, check=True: sent.append(words) or code
        )
        return App(REPO, "posix").run([*argv]), capsys.readouterr().out, sent

    return run


@pytest.mark.parametrize(("name", "action"), [("reboot", "reboot"), ("shutdown", "poweroff")])
def test_a_yes_sends_the_command_and_a_lost_connection_is_success(power, name, action):
    code, text, (words,) = power(name, "pi")
    assert code == 0 and words[-2:] == ["me@10.0.0.101", f"sudo systemctl {action}"]
    assert f"asked to {'reboot' if name == 'reboot' else 'turn off'}" in text


def test_without_a_yes_the_computer_stays_on(power):
    code, text, sent = power("reboot", "pi", answer="")
    assert code == 1 and not sent and "pi stays on" in text


def test_a_computer_that_runs_the_rover_is_not_rebooted(power):
    code, text, sent = power("reboot", "pi", running=["wheel_controller"])
    assert code == 1 and not sent and "wheel_controller" in text and "rover down" in text
    assert len(power("reboot", "pi", "--force", running=["wheel_controller"])[2]) == 1


def test_a_wrong_password_is_a_failure(power):
    assert power("shutdown", "pi", code=1)[0] == 1
