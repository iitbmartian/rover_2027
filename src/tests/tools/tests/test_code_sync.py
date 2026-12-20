"""rover sync over the primary computer. Every computer is a home folder here, and `ssh` a
stand-in that runs the script in the home folder of its target; the rest is the real code."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from code_sync.device import Device, Order
from code_sync.folder import CodeFolder
from code_sync.laptop import LaptopSync, Settings, Wish
from code_sync.packages import PackagePlan
from code_sync.remote import Remote
from code_sync.store import HEAD, CodeStore, StoreError

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
SETTINGS = Settings.load(REPO / "configs" / "stack" / "sync.yaml")
SSH = """\
#!/bin/bash
while [[ $1 == -* ]]; do case $1 in -o|-i) shift 2 ;; *) shift ;; esac; done
home=@/${1#*@}; shift
[ -e "$home" ] || { echo "ssh: no route to host" >&2; exit 255; }
cd "$home" && HOME=$home exec bash -c "$*"
"""
COLCON = """\
#!/bin/bash
[ "$1" = list ] && { echo rover_msgs; exit; }
[ -e "$HOME/broken" ] && { echo "error: expected ;"; exit 2; }
echo "$*" >> "$HOME/builds"
"""
FILES = {
    "README.md": "one\ntwo\nthree\nfour\nfive\n",
    "configs/gains.yaml": "kp: 1\n\n\n\nkd: 2\n",
    "src/a/package.xml": "<name>rover_a</name>",
    "src/a/rover_a/node.py": "print(1)\n",
    "src/a/src/a.cpp": "int a;\n",
    "src/rover_msgs/package.xml": "<name>rover_msgs</name>",
    "src/rover_msgs/msg/A.msg": "float64 a\n",
    "tools/rover": "#!/bin/sh\n",
}


class Rover:
    """Home folders of computers, and what `rover sync` says on a laptop."""

    def __init__(self, root):
        self.root, self.said = root, []
        for name in ("nuc", "pi"):
            (root / name).mkdir()

    def laptop(self, name) -> Path:
        """The checkout of a laptop with the code in it."""
        repo = self.root / name / "repo"
        for path, text in FILES.items():
            self.write(repo, path, text)
        for folder in ("code_sync", "connect", "stack"):  # they run on the other computers
            ignored = shutil.ignore_patterns("__pycache__")
            shutil.copytree(REPO / "tools" / folder, repo / "tools" / folder, ignore=ignored)
        (repo / "tools" / "rover").chmod(0o755)
        return repo

    @staticmethod
    def write(repo, path, text):
        (repo / path).parent.mkdir(parents=True, exist_ok=True)
        (repo / path).write_text(text)

    def sync(self, repo, answer=None, **wish) -> int:
        """answer: what the person types; None says yes by the option."""
        self.said = []
        copies = [{"name": "pi", "target": "me@pi", "checkout": "~/code"}]
        sync = LaptopSync(
            repo,
            SETTINGS,
            {"name": "nuc", "checkout": "~/code"},
            copies,
            Remote("me@nuc"),
            self.said.append,
            ask=lambda question: answer,
            home=repo.parent,
        )
        return sync.run(Wish(yes=answer is None, **wish))

    @property
    def text(self) -> str:
        return "\n".join(self.said)

    def read(self, computer, path) -> str:
        return (self.root / computer / "code" / path).read_text()

    def builds(self, computer) -> list:
        """The packages of each build there so far."""
        file = self.root / computer / "builds"
        lines = file.read_text().splitlines() if file.exists() else []
        return [line.partition("--packages-")[2] for line in lines]

    def version(self, computer="nuc") -> int:
        store = CodeStore(self.root / computer / ".rover" / "code.git")
        return store.number(store.read(HEAD))


@pytest.fixture
def rover(tmp_path, monkeypatch):
    programs = tmp_path / "bin"
    programs.mkdir()
    for name, text in (("ssh", SSH.replace("@/", f"{tmp_path}/", 1)), ("colcon", COLCON)):
        (programs / name).write_text(text)
        (programs / name).chmod(0o755)
    monkeypatch.setenv("PATH", f"{programs}:{os.environ['PATH']}")
    return Rover(tmp_path)


@pytest.fixture
def synced(rover):
    """(rover, laptop A, laptop B), all on version 1."""
    a, b = rover.laptop("a"), rover.laptop("b")
    assert rover.sync(a) == 0 and rover.sync(b) == 0
    assert rover.version() == 1
    return rover, a, b


# -- how the code moves ------------------------------------------------------------------------
def test_the_first_sync_fills_the_primary_and_its_copies(rover):
    repo = rover.laptop("a")
    (repo / "link").symlink_to("README.md")
    rover.write(repo, "build/x", "never copied")
    rover.write(repo, "src/a/.git/config", "never copied")
    assert rover.sync(repo) == 0, rover.text
    for computer in ("nuc", "pi"):
        code = rover.root / computer / "code"
        assert rover.read(computer, "src/a/src/a.cpp") == "int a;\n"
        assert os.readlink(code / "link") == "README.md"
        assert os.access(code / "tools" / "rover", os.X_OK)
        assert not (code / "build").exists() and not (code / "src/a/.git").exists()
        assert rover.builds(computer) == ["skip rover_tests"]
    assert "version 1" in rover.text


def test_a_change_goes_everywhere_and_builds_only_its_package(synced):
    rover, a, _ = synced
    rover.write(a, "src/a/src/a.cpp", "int b;\n")
    assert rover.sync(a) == 0
    for computer in ("nuc", "pi"):
        assert rover.read(computer, "src/a/src/a.cpp") == "int b;\n"
        assert rover.builds(computer)[1:] == ["select rover_a"]
    assert rover.version() == 2 and rover.version("pi") == 2


def test_a_python_change_needs_no_build_and_a_deleted_file_goes(synced):
    rover, a, _ = synced
    rover.write(a, "src/a/rover_a/node.py", "print(2)\n")
    (a / "README.md").unlink()
    assert rover.sync(a) == 0
    assert rover.read("pi", "src/a/rover_a/node.py") == "print(2)\n"
    assert not (rover.root / "pi/code/README.md").exists()
    assert len(rover.builds("pi")) == 1


def test_a_sync_without_a_change_makes_no_version(synced):
    rover, a, _ = synced
    assert rover.sync(a, answer="") == 0  # and asks nothing
    assert rover.version() == 1 and "up to date" in rover.text


def test_the_never_list_is_left_alone_there(synced):
    rover, a, _ = synced
    rover.write(rover.root / "pi/code", "install/x", "built there")
    rover.write(a, "README.md", "new\n")
    assert rover.sync(a) == 0 and rover.read("pi", "install/x") == "built there"


# -- what a person decides ---------------------------------------------------------------------
@pytest.mark.parametrize(
    ("wish", "answer", "code"), [({"preview": True}, None, 0), ({}, "", 1), ({}, "n", 1)]
)
def test_nothing_changes_without_a_yes(synced, wish, answer, code):
    rover, a, _ = synced
    rover.write(a, "README.md", "new\n")
    assert rover.sync(a, answer=answer, **wish) == code
    assert rover.version() == 1 and rover.read("pi", "README.md") == FILES["README.md"]
    assert "changed  README.md" in rover.text


def test_two_laptops_change_other_lines_of_one_file(synced):
    rover, a, b = synced
    rover.write(a, "configs/gains.yaml", "kp: 5\n\n\n\nkd: 2\n")
    rover.write(b, "configs/gains.yaml", "kp: 1\n\n\n\nkd: 7\n")
    assert rover.sync(a) == 0 and rover.sync(b) == 0, rover.text
    both = "kp: 5\n\n\n\nkd: 7\n"
    assert (b / "configs/gains.yaml").read_text() == both
    assert rover.read("nuc", "configs/gains.yaml") == rover.read("pi", "configs/gains.yaml") == both
    assert rover.sync(a) == 0 and (a / "configs/gains.yaml").read_text() == both


def test_two_laptops_change_the_same_line_and_nothing_is_lost(synced):
    rover, a, b = synced
    rover.write(a, "configs/gains.yaml", "kp: 5\n\n\n\nkd: 2\n")
    rover.write(b, "configs/gains.yaml", "kp: 9\n\n\n\nkd: 2\n")
    assert rover.sync(a) == 0
    with pytest.raises(StoreError, match=r"same lines of configs/gains\.yaml"):
        rover.sync(b)
    assert "kp: 9" in (b / "configs/gains.yaml").read_text()
    assert "kp: 5" in rover.read("pi", "configs/gains.yaml") and rover.version() == 2


def test_a_folder_that_never_synced_is_asked_which_side_counts(synced):
    rover, _, _ = synced
    new = rover.laptop("c")
    rover.write(new, "README.md", "mine\n")
    with pytest.raises(StoreError, match="never synced, and 1 files differ"):
        rover.sync(new)
    assert rover.sync(new, first="take") == 0
    assert (new / "README.md").read_text() == FILES["README.md"]
    kept = list((new.parent / ".rover" / "kept").rglob("README.md"))
    assert [file.read_text() for file in kept] == ["mine\n"]
    other = rover.laptop("d")
    rover.write(other, "README.md", "theirs\n")
    assert rover.sync(other, first="send") == 0 and rover.read("pi", "README.md") == "theirs\n"


# -- the rover computers -----------------------------------------------------------------------
def test_files_made_on_a_copy_by_hand_are_listed_and_copied_aside(synced):
    rover, a, _ = synced
    rover.write(rover.root / "pi/code", "README.md", "by hand\n")
    rover.write(rover.root / "pi/code", "src/a/calibration.py", "work\n")
    assert rover.sync(a, preview=True) == 0
    assert "src/a/calibration.py" in rover.text
    assert rover.read("pi", "README.md") == "by hand\n"
    assert rover.sync(a) == 0
    assert rover.read("pi", "README.md") == FILES["README.md"]
    kept = rover.root / "pi/.rover/kept"
    assert {file.read_text() for file in kept.rglob("*") if file.is_file()} == {
        "by hand\n",
        "work\n",
    }


def test_files_made_by_hand_stop_a_copy_when_nobody_saw_them(synced):
    rover, _, _ = synced
    home = rover.root / "pi"
    rover.write(home / "code", "README.md", "by hand\n")
    device = Device("pi", "~/code", home)
    row = device.take(Order(device.store.read(HEAD), 1, SETTINGS.never))
    assert not row.good and rover.read("pi", "README.md") == "by hand\n"


def test_a_copy_that_was_off_gets_the_version_later(synced):
    rover, a, _ = synced
    (rover.root / "pi").rename(rover.root / "off")
    rover.write(a, "README.md", "new\n")
    assert rover.sync(a) == 1 and "no answer" in rover.text
    assert rover.read("nuc", "README.md") == "new\n"
    (rover.root / "off").rename(rover.root / "pi")
    assert rover.sync(a) == 0 and rover.read("pi", "README.md") == "new\n"


def test_a_computer_where_the_rover_runs_waits(synced):
    rover, a, _ = synced
    node = rover.root / "pi/code/install/rover_a/lib/rover_a/wheel_node"
    rover.write(node.parent, node.name, "import time\nprint(1, flush=True)\ntime.sleep(60)\n")
    rover.write(a, "README.md", "new\n")
    with subprocess.Popen([sys.executable, node], stdout=subprocess.PIPE) as running:
        try:
            running.stdout.readline()
            assert rover.sync(a) == 1 and "waits: wheel_node runs there" in rover.text
            assert rover.read("pi", "README.md") == FILES["README.md"]
            assert rover.read("nuc", "README.md") == "new\n"
        finally:
            running.kill()
    assert rover.sync(a) == 0 and rover.read("pi", "README.md") == "new\n"


def test_a_failed_build_is_told_and_tried_again(synced):
    rover, a, _ = synced
    (rover.root / "pi" / "broken").touch()
    rover.write(a, "src/a/src/a.cpp", "int b\n")
    assert rover.sync(a) == 1 and "expected ;" in rover.text
    (rover.root / "pi" / "broken").unlink()
    assert rover.sync(a) == 0 and rover.builds("pi")[-1] == "select rover_a"


def test_a_version_that_came_in_between_is_joined_and_not_replaced(synced, monkeypatch):
    rover, a, b = synced
    rover.write(a, "README.md", "from a\n")
    rover.write(b, "configs/gains.yaml", "kp: 3\n")
    real, calls = LaptopSync._agreed, []

    def slow(self, *values):
        if not calls:
            calls.append(1)
            assert rover.sync(a) == 0
        return real(self, *values)

    monkeypatch.setattr(LaptopSync, "_agreed", slow)
    assert rover.sync(b) == 0
    assert rover.read("pi", "README.md") == "from a\n"
    assert rover.read("pi", "configs/gains.yaml") == "kp: 3\n" and rover.version() == 3


def test_a_folder_of_something_else_is_refused(rover):
    rover.write(rover.root / "nuc/code", "photo.txt", "mine")
    assert rover.sync(rover.laptop("a")) == 1
    assert "something else" in rover.text and rover.read("nuc", "photo.txt") == "mine"


@pytest.mark.parametrize("folder", ["~", "/", "", "."])
def test_the_home_folder_is_never_a_checkout(tmp_path, folder):
    with pytest.raises(StoreError, match="no folder of its own"):
        Device("pi", folder, tmp_path)


# -- a copy that breaks off ---------------------------------------------------------------------
def test_a_full_disk_leaves_the_old_version(tmp_path, monkeypatch):
    store, folder = CodeStore(tmp_path / "s").open(), CodeFolder(tmp_path / "code")
    for number in range(3):
        Rover.write(folder.root, f"{number}", "old")
    old = folder.entries(store)
    for number in range(3):
        Rover.write(folder.root, f"{number}", "new")
    new = folder.entries(store)
    folder.bring(store, new, old)
    real, made = CodeFolder._make, []

    def make(*values):
        made.append(1)
        if len(made) == 3:
            raise OSError("No space left on device")
        real(*values)

    monkeypatch.setattr(CodeFolder, "_make", staticmethod(make))
    with pytest.raises(OSError, match="No space"):
        folder.bring(store, old, new)
    assert folder.entries(store) == old and not (folder.root / ".rover-new").exists()


def test_half_a_version_is_finished_and_is_nobodys_work(synced):
    rover, a, _ = synced
    rover.write(a, "README.md", "new\n")
    assert rover.sync(a) == 0
    device = Device("pi", "~/code", rover.root / "pi")
    version = device.store.read(HEAD)
    old = device.store.git("rev-parse", f"{version}~1").decode().strip()
    # the power went off after README.md of the new version was in place
    device._remember(type(device.taken())(applied=old, applying=version, built=old))
    row = device.take(Order(old, 1, SETTINGS.never))
    assert row.good and not row.own and rover.read("pi", "README.md") == FILES["README.md"]


# -- the packages ------------------------------------------------------------------------------
def test_messages_build_what_depends_on_them(tmp_path):
    for path, text in FILES.items():
        Rover.write(tmp_path, path, text)
    plan = PackagePlan(tmp_path)
    build = plan.build([("changed", "src/rover_msgs/msg/A.msg"), ("deleted", "configs/x.yaml")])
    assert build.packages == ("rover_configs", "rover_msgs")
    assert build.dependents == ("rover_msgs",) and build.removed == ("rover_configs",)
    assert not plan.build([("changed", "configs/gains.yaml"), ("new", "docs/x.md")])
