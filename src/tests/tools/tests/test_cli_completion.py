"""rover completion: the bash script and what it completes."""

import shutil
import subprocess
from pathlib import Path

import pytest

from app.command_index import CommandIndex
from app.main import App

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]


@pytest.fixture(scope="module")
def script():
    index = CommandIndex(App(REPO, "posix")._context(dry_run=True))
    return index.commands["completion"].script()


def complete(script, line):
    """The words bash offers for the command line, completed at its end."""
    words = ["rover", *line.split(" ")]
    program = "\n".join(
        [
            script,
            f"COMP_WORDS=({' '.join(repr(w) for w in words)})",
            f"COMP_CWORD={len(words) - 1}",
            "_rover",
            'printf "%s\\n" "${COMPREPLY[@]}"',
        ]
    )
    done = subprocess.run(["bash", "-c", program], capture_output=True, text=True, check=True)
    return done.stdout.split()


def test_the_command_prints_the_script(capsys, script):
    assert App(REPO, "posix").run(["completion"]) == 0
    assert capsys.readouterr().out == script + "\n"
    assert "complete -o default -F _rover rover" in script


def test_each_command_lists_its_fixed_words_options_and_packages(script):
    case = {
        line.split(")")[0].strip(): line.split('"')[1].split()
        for line in script.splitlines()
        if ') words="' in line
    }
    assert {"start", "stop", "restart", "status", "doctor", "--bus"} <= set(case["can"])
    assert {"lint", "unit", "sim", "--layer", "--cov", "rover_can_bus"} <= set(case["test"])
    assert {"rover_can_bus", "rover_msgs"} <= set(case["build"])
    assert {"record", "play"} == set(case["bag"])
    assert {"sim", "can"} <= set(case["launch"])
    assert {"build", "completion"} <= set(case["help"])
    assert "ros2" not in case


@pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")
@pytest.mark.parametrize(
    ("line", "expected"),
    [
        ("b", {"build", "bag", "bench"}),
        (
            "--dry-run c",
            {"check", "create", "can", "connect", "copy", "completion", "calibrate"},
        ),
        ("can st", {"start", "stop", "status"}),
        ("test li", {"lint"}),
        ("build rover_ca", {"rover_can_boards", "rover_can_bus", "rover_cameras"}),
    ],
)
def test_bash_completes_the_last_word(script, line, expected):
    assert set(complete(script, line)) == expected
