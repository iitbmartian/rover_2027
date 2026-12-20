"""rover connect: addresses from numbers, the SSH files, the key, waiting and the list."""

import os
import stat
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from app.main import App
from app.output import PlainOutput
from connect.computer_probe import ComputerProbe
from connect.keys import Keys
from connect.profiles import Profiles
from connect.setup import ConnectSetup
from connect.ssh_command import SshCommand
from connect.ssh_profiles import INCLUDE
from connect.waiter import Waiter
from stack.network import ComputersError, Network
from stack.own_file import Own

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
PREFIX = "10.0.0"


@pytest.fixture
def profiles(tmp_path, monkeypatch):
    """The profiles of a laptop with an empty home folder."""
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.delenv("ROVER_COMPUTER", raising=False)
    return Profiles.of(REPO)


def mode(path):
    return stat.S_IMODE(path.stat().st_mode)


# -- the numbers -------------------------------------------------------------------------------
def test_a_number_and_the_network_make_the_address(profiles):
    assert profiles.joined(Own(network=PREFIX)).get("pi").address == "10.0.0.101"
    assert profiles.joined(Own()).get("pi").address == ""


def test_a_given_address_replaces_the_number(profiles):
    own = Own(network=PREFIX, computers={"pi": {"address": "10.9.9.9", "user": "me"}})
    assert profiles.joined(own).get("pi").target == "me@10.9.9.9"


def test_a_number_outside_its_band_or_used_twice_is_refused():
    network = Network({"rover_computers": (101, 110)}, {"rover_router": 105})
    with pytest.raises(ComputersError, match="pi has number 120, outside 101-110"):
        network.check({"pi": 120})
    with pytest.raises(ComputersError, match="nuc and pi both have number 102"):
        network.check({"pi": 102, "nuc": 102})
    with pytest.raises(ComputersError, match="pi and rover_router both"):
        network.check({"pi": 105})
    network.check({"pi": 102, "nuc": None})


def test_bands_that_overlap_are_refused():
    with pytest.raises(ComputersError, match="one and two overlap"):
        Network.parse({"bands": {"two": [105, 112], "one": [101, 110]}, "gear": {}})


def test_two_computers_with_one_address_are_refused(profiles):
    with pytest.raises(ComputersError, match="pi and nuc have one address"):
        profiles.joined(Own(network=PREFIX, computers={"nuc": {"address": "10.0.0.101"}}))


@pytest.mark.parametrize("network", ["10.0", "10.0.0.1", "10.0.300", "a.b.c"])
def test_a_wrong_network_is_refused(profiles, network):
    with pytest.raises(ComputersError, match="not three numbers"):
        profiles.save(Own(network=network))
    assert not profiles.own.path.exists()


# -- what is kept ------------------------------------------------------------------------------
def test_the_own_file_comes_back_as_written_and_is_private(profiles):
    own = Own("laptop", PREFIX, {"pi": {"user": "me", "checkout": "~/my rover"}})
    profiles.save(own)
    assert profiles.own.read() == own and mode(profiles.own.path) == 0o600


def test_an_address_that_the_number_gives_is_not_kept_twice(profiles):
    profiles.save(Own(network=PREFIX, computers={"pi": {"checkout": "~/r"}}))
    profiles.remember("pi", "me@10.0.0.101")
    assert profiles.own.read().computers == {"pi": {"checkout": "~/r", "user": "me"}}
    profiles.remember("pi", "me@10.7.7.7")
    assert profiles.computers().reach("pi").target == "me@10.7.7.7"
    profiles.remember("pi", "rover-pi")  # its own alias
    assert profiles.computers().reach("pi").target == "me@10.7.7.7"


@pytest.mark.parametrize("target", ["-oProxyCommand=x", "pi@-x", "a b", ""])
def test_a_target_that_is_an_option_is_not_kept(profiles, target):
    with pytest.raises(ComputersError):
        profiles.remember("pi", target)


def test_the_address_of_the_earlier_file_moves_over_once(profiles):
    old = profiles.own.path.with_name("pi")
    old.parent.mkdir(parents=True)
    old.write_text("me@10.1.1.1\n")
    profiles.take_over()
    assert profiles.computers().get("pi").target == "me@10.1.1.1" and not old.exists()


def test_a_known_address_wins_over_the_earlier_file(profiles):
    profiles.save(Own(network=PREFIX))
    old = profiles.own.path.with_name("pi")
    old.write_text("me@10.1.1.1\n")
    profiles.take_over()
    assert profiles.computers().get("pi").address == "10.0.0.101" and old.exists()


# -- the SSH files -----------------------------------------------------------------------------
def test_the_ssh_files_are_read_by_ssh_itself(profiles):
    profiles.ssh.write(profiles.joined(Own(network=PREFIX, computers={"pi": {"user": "me"}})))
    for name in ("rover-pi", "10.0.0.101"):  # the alias, and the address that the tools use
        words = ["ssh", "-G", "-F", str(profiles.ssh.path), name]
        told = subprocess.run(words, capture_output=True, text=True, check=True).stdout
        assert "hostname 10.0.0.101\n" in told and "user me\n" in told
        assert "identityfile ~/.ssh/rover_ed25519\n" in told
    assert mode(profiles.ssh.path) == 0o600 and mode(profiles.ssh.folder) == 0o700
    assert "jetson" not in profiles.ssh.path.read_text()


def test_a_key_the_laptop_already_uses_stays_in_the_entry(profiles):
    profiles.ssh.folder.mkdir()
    (profiles.ssh.folder / "id_ed25519").touch()
    text = profiles.ssh.text(profiles.joined(Own(network=PREFIX)))
    assert "~/.ssh/id_ed25519" in text and "id_rsa" not in text


def test_the_include_line_goes_on_top_once_and_the_rest_stays(profiles):
    config = profiles.ssh.folder / "config"
    config.parent.mkdir()
    config.write_text("Host other\n  User x\n")
    config.chmod(0o644)
    for _ in range(2):
        profiles.ssh.write(profiles.joined(Own(network=PREFIX)))
    assert config.read_text() == f"{INCLUDE}\n\nHost other\n  User x\n"
    assert mode(config) == 0o644


def test_a_new_address_reaches_the_ssh_file_of_a_laptop_that_was_set_up(profiles):
    profiles.save(Own(network=PREFIX))
    assert not profiles.ssh.path.exists()  # never set up: nothing is written under ~/.ssh
    profiles.ssh.write(profiles.computers())
    profiles.remember("pi", "me@10.7.7.7")
    assert "HostName 10.7.7.7" in profiles.ssh.path.read_text()


# -- the command lines -------------------------------------------------------------------------
def test_only_a_tool_in_a_terminal_may_ask_for_a_password():
    assert "BatchMode=yes" in SshCommand("me@x").run("date")
    assert "BatchMode=yes" not in SshCommand("me@x", ask=True).run("date")
    assert SshCommand("me@x").run("date")[-2:] == ["me@x", "date"]
    assert SshCommand("me@x").terminal("date")[:2] == ["ssh", "-t"]


@pytest.mark.parametrize(
    ("path", "word"),
    [("~/rover", "~/rover"), ("~/my rover", "~/'my rover'"), ("/a;b", "'/a;b'"), ("r", "r")],
)
def test_a_folder_is_one_word_and_keeps_the_home_sign(path, word):
    assert SshCommand.folder(path) == word


# -- the key -----------------------------------------------------------------------------------
class FakeRun:
    """Takes command lines; `accepts` says whether the far side lets the key in."""

    def __init__(self, accepts=False, copy_works=True):
        self.accepts, self.copy_works, self.asked = accepts, copy_works, []

    def __call__(self, words):
        self.asked.append([str(w) for w in words])
        if words[0] == "ssh":
            return 0 if self.accepts else 255
        if words[0] == "ssh-copy-id":
            self.accepts = self.copy_works
        return 0

    @property
    def programs(self):
        return [words[0] for words in self.asked]


def test_a_key_is_made_once(tmp_path):
    def run(words):
        return subprocess.run([str(w) for w in words]).returncode

    keys = Keys(tmp_path / ".ssh", run)
    assert keys.make() == 0
    made = keys.path.read_text()
    assert keys.make() == 0 and keys.path.read_text() == made and mode(keys.path) == 0o600


def test_the_key_is_installed_where_it_is_missing_and_proved(tmp_path):
    run = FakeRun()
    assert Keys(tmp_path, run).install("me@x") == 0
    assert run.programs == ["ssh", "ssh-copy-id", "ssh"]
    assert Keys(tmp_path, run).install("me@x") == 0 and run.programs[3:] == ["ssh"]
    assert "ControlPath=none" in run.asked[0]  # an open connection proves nothing


def test_a_key_that_is_not_let_in_is_a_failure(tmp_path):
    assert Keys(tmp_path, FakeRun(copy_works=False)).install("me@x") == 1


def test_a_computer_learns_its_name_once(tmp_path):
    home, run = tmp_path / "pi", FakeRun()
    Keys(tmp_path, run).leave_name("me@x", "pi")
    script, own = run.asked[-1][-1], home / ".config/rover/computers.yaml"
    for _ in range(2):
        subprocess.run(["sh", "-c", script], env={**os.environ, "HOME": str(home)}, check=True)
    assert own.read_text() == "this: pi\n"


# -- waiting -----------------------------------------------------------------------------------
class Boot:
    """A computer that answers after some seconds, with a clock that only sleeping moves."""

    def __init__(self, after):
        self.now, self.after, self.pauses = 0.0, after, []

    def connect(self, address, timeout):
        if self.now < self.after:
            raise ConnectionRefusedError
        return SimpleNamespace(close=lambda: None)

    def sleep(self, seconds):
        self.pauses.append(seconds)
        self.now += seconds

    def waiter(self):
        return Waiter(self.connect, lambda: self.now, self.sleep)


def test_waiting_pauses_longer_each_time_until_the_computer_answers():
    boot, said = Boot(after=14), []
    assert boot.waiter().wait("x", 120, said.append)
    assert boot.pauses == [1, 2, 4, 5, 5] and said == [0, 1, 3, 7, 12]


def test_waiting_ends_at_its_limit():
    boot = Boot(after=99)
    assert not boot.waiter().wait("x", 10, lambda s: None)
    assert boot.now == 10


# -- the setup ---------------------------------------------------------------------------------
def test_the_setup_asks_once_writes_the_files_and_installs_the_key(profiles, capsys):
    answers = iter(["", PREFIX, "", "me", "~/r"])  # this, network, address, user, folder
    run = FakeRun()
    keys = Keys(profiles.ssh.folder, run)
    setup = ConnectSetup(profiles, keys, Boot(0).waiter(), PlainOutput(), lambda q: next(answers))
    assert setup.run("pi") == 0
    assert profiles.own.read() == Own("laptop", PREFIX, {"pi": {"user": "me", "checkout": "~/r"}})
    assert "Host rover-pi 10.0.0.101" in profiles.ssh.path.read_text()
    assert run.programs == ["ssh-keygen", "ssh", "ssh-copy-id", "ssh", "ssh"]
    assert "pi: ready" in capsys.readouterr().out


def test_running_the_setup_again_with_enter_changes_nothing(profiles):
    own = Own("laptop", PREFIX, {"pi": {"user": "me", "checkout": "~/r"}, "nuc": {"user": "me"}})
    profiles.save(own)
    keys = Keys(profiles.ssh.folder, FakeRun(accepts=True))
    setup = ConnectSetup(profiles, keys, Boot(0).waiter(), PlainOutput(), lambda q: "")
    assert setup.run() == 0 and profiles.own.read() == own  # the Jetson has no number


def test_the_setup_finds_the_network_in_an_address_that_was_typed_before(profiles):
    profiles.save(Own("laptop", "", {"pi": {"address": "10.0.0.101", "user": "me"}}))
    keys = Keys(profiles.ssh.folder, FakeRun(accepts=True))
    ConnectSetup(profiles, keys, Boot(0).waiter(), PlainOutput(), lambda q: "").run("pi")
    assert profiles.own.read() == Own("laptop", PREFIX, {"pi": {"user": "me"}})


def test_the_setup_leaves_the_key_for_later_when_the_computer_is_off(profiles, capsys):
    profiles.save(Own("laptop", PREFIX, {"pi": {"user": "me"}}))
    run = FakeRun()
    waiter = Boot(99).waiter()
    keys = Keys(profiles.ssh.folder, run)
    assert ConnectSetup(profiles, keys, waiter, PlainOutput(), lambda q: "").run("pi") == 1
    assert run.programs == ["ssh-keygen"] and "Run this again" in capsys.readouterr().out
    assert profiles.ssh.path.exists()


def test_the_setup_without_a_terminal_says_so(profiles):
    def closed(question):
        raise EOFError

    with pytest.raises(ComputersError, match="in a terminal"):
        ConnectSetup(profiles, None, None, PlainOutput(), closed).run("pi")
    assert not profiles.own.path.exists()


# -- the list ----------------------------------------------------------------------------------
def rows(profiles, stdout="", code=0, stderr="", after=0):
    def run(words, **_):
        if words[0] == "ping":
            return SimpleNamespace(returncode=0 if words[-1].endswith(".1") else 1)
        return SimpleNamespace(returncode=code, stdout=stdout, stderr=stderr)

    computers = profiles.joined(Own("laptop", PREFIX, {"pi": {"user": "me"}}))
    probe = ComputerProbe(computers, "laptop", Boot(after).waiter(), run, lambda: 100000.0)
    return {row.name: row for row in probe.rows()}


def test_the_list_has_the_folder_the_branch_and_the_clock(profiles):
    found = rows(profiles, "folder=yes\nbranch=main\nclock=64000\n")
    assert found["pi"].note.endswith("branch main  clock 10 h behind") and found["pi"].answers
    assert found["jetson"].note == "no address yet" and found["laptop"].note == "this computer"
    assert found["rover_router"].answers and not found["base_router"].answers


def test_the_list_says_what_is_wrong(profiles):
    assert "a copy  clock ok" in rows(profiles, "folder=yes\nbranch=\nclock=99999\n")["pi"].note
    assert "no folder" in rows(profiles, "clock=99999\n")["pi"].note
    refused = rows(profiles, code=255, stderr="Permission denied (publickey).\n")["pi"]
    assert not refused.answers and "Permission denied" in refused.note
    assert rows(profiles, after=99)["pi"].note == "no answer"


# -- the command -------------------------------------------------------------------------------
def told(capsys, *argv):
    try:
        code = App(REPO, "posix").run([*argv])
    except SystemExit as stop:
        code = stop.code
    return code, capsys.readouterr().out


def test_connect_opens_a_shell_in_the_folder(profiles, capsys):
    profiles.save(Own("laptop", PREFIX, {"pi": {"user": "me", "checkout": "~/r"}}))
    code, text = told(capsys, "--dry-run", "connect", "pi")
    assert code == 0 and "$ ssh -t " in text and "me@10.0.0.101 cd ~/r ||" in text


@pytest.mark.parametrize(
    ("name", "words"),
    [
        ("rover_router", "has no shell"),
        ("laptop", "this computer is laptop"),
        ("toaster", "is not a computer"),
        ("jetson", "jetson has no address: rover connect --setup jetson"),
    ],
)
def test_connect_refuses_what_has_no_shell(profiles, capsys, name, words):
    profiles.save(Own("laptop", PREFIX))
    code, text = told(capsys, "--dry-run", "connect", name)
    assert code == 1 and words in text


def test_connect_on_another_network_says_so_without_waiting(profiles, capsys, monkeypatch):
    profiles.save(Own("laptop", PREFIX, {"pi": {"user": "me"}}))
    monkeypatch.setattr(Waiter, "answers", lambda *a, **k: False)
    monkeypatch.setattr(Waiter, "source", staticmethod(lambda address: "172.16.0.5"))
    monkeypatch.setattr(Waiter, "wait", lambda *a: pytest.fail("it waited"))
    code, text = told(capsys, "connect", "pi")
    assert code == 1 and "not on the rover network (10.0.0.x)" in text


def test_a_dry_setup_writes_nothing(profiles, capsys, tmp_path):
    code, text = told(capsys, "--dry-run", "connect", "--setup", "pi")
    assert code == 0 and "write" in text and not list(tmp_path.iterdir())
