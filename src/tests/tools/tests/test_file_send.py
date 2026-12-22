"""A panel Save sends one file over the primary computer, and the next rover sync stays clean."""

# ruff: noqa: F811 - pytest passes the imported fixtures by name

import subprocess
import sys

import pytest
from code_sync_rover import FILES, SETTINGS, rover, synced  # noqa: F401 (fixtures)

from code_sync.file_send import FileSend
from code_sync.remote import Remote

pytestmark = pytest.mark.unit

GAINS = "configs/gains.yaml"


def send(rover, repo, after, before=FILES[GAINS], path=GAINS):
    """Save on the laptop, then send the file as the panel does."""
    rover.write(repo, path, after)
    copies = [{"name": "pi", "target": "me@pi", "checkout": "~/code"}]
    sending = FileSend(
        repo, SETTINGS, {"name": "nuc", "checkout": "~/code"}, copies, Remote("me@nuc"),
        needed="pi", home=repo.parent,
    )  # fmt: skip
    return sending.store(path, before, after)


def test_only_the_saved_file_reaches_the_primary_and_the_pi(synced):
    rover, a, _ = synced
    rover.write(a, "README.md", "half done\n")
    assert send(rover, a, "kp: 3\n\n\n\nkd: 2\n") == ""
    for computer in ("nuc", "pi"):
        assert rover.read(computer, GAINS) == "kp: 3\n\n\n\nkd: 2\n"
        assert rover.read(computer, "README.md") == FILES["README.md"]
    assert rover.version() == 2


def test_the_next_sync_finds_no_conflict_and_nothing_made_by_hand(synced):
    rover, a, b = synced
    assert send(rover, a, "kp: 3\n\n\n\nkd: 2\n") == ""
    rover.write(a, "README.md", "new\n")
    assert rover.sync(a) == 0
    assert "by hand" not in rover.text and rover.read("pi", "README.md") == "new\n"
    assert rover.sync(b) == 0 and (b / GAINS).read_text() == "kp: 3\n\n\n\nkd: 2\n"


def test_it_sends_while_the_rover_runs_and_builds_nothing(synced):
    rover, a, _ = synced
    node = rover.root / "pi/code/install/rover_a/lib/rover_a/wheel_node"
    rover.write(node.parent, node.name, "import time\nprint(1, flush=True)\ntime.sleep(60)\n")
    built = len(rover.builds("pi"))
    with subprocess.Popen([sys.executable, node], stdout=subprocess.PIPE) as running:
        try:
            running.stdout.readline()
            assert send(rover, a, "kp: 3\n\n\n\nkd: 2\n") == ""
        finally:
            running.kill()
    assert rover.read("pi", GAINS) == "kp: 3\n\n\n\nkd: 2\n"
    assert len(rover.builds("pi")) == built


def test_a_primary_that_is_off_is_told(synced):
    rover, a, _ = synced
    (rover.root / "nuc").rename(rover.root / "off")
    assert "no route" in send(rover, a, "kp: 3\n\n\n\nkd: 2\n")


def test_a_pi_that_is_off_is_told_and_the_primary_keeps_its_version(synced):
    rover, a, _ = synced
    (rover.root / "pi").rename(rover.root / "off")
    assert send(rover, a, "kp: 3\n\n\n\nkd: 2\n") == "pi: no answer"
    assert rover.version() == 1


def test_a_file_the_primary_has_otherwise_is_not_sent(synced):
    rover, a, _ = synced
    problem = send(rover, a, "kp: 3\n\n\n\nkd: 2\n", before="kp: 9\n")
    assert "differs" in problem and rover.version() == 1


@pytest.mark.parametrize("change", ["behind", "by hand"])
def test_a_pi_that_would_take_more_than_the_file_is_not_sent(synced, change):
    rover, a, _ = synced
    if change == "behind":
        (rover.root / "pi").rename(rover.root / "off")
        rover.write(a, "README.md", "new\n")
        rover.sync(a)
        (rover.root / "off").rename(rover.root / "pi")
    else:
        rover.write(rover.root / "pi/code", "README.md", "by hand\n")
    version = rover.version()
    words = "is behind" if change == "behind" else "has files made by hand"
    assert send(rover, a, "kp: 3\n\n\n\nkd: 2\n") == f"pi {words}: run rover sync"
    assert rover.version() == version and rover.read("pi", GAINS) == FILES[GAINS]
