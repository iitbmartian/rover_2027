"""Fake rover computers for the tests of rover sync: every computer is a home folder, and `ssh`
a stand-in that runs the script in the home folder of its target; the rest is the real code."""

import os
import shutil
from pathlib import Path

import pytest

from code_sync.laptop import LaptopSync, Settings, Wish
from code_sync.remote import Remote
from code_sync.store import HEAD, CodeStore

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
