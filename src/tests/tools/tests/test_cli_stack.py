"""rover stack: the script of the rover computer, and the joystick of another computer."""

import subprocess
import uuid
from pathlib import Path

import pytest

from app.main import App

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
SCRIPT = f"bash {REPO}/tools/pi/rover.sh"


@pytest.fixture
def dry(capsys):
    """(exit code, command lines) of a dry run."""

    def run(*argv):
        try:
            code = App(REPO, "posix").run(["--dry-run", "stack", *argv])
        except SystemExit as stop:
            code = stop.code
        printed = capsys.readouterr().out.splitlines()
        return code, [line[2:] for line in printed if line.startswith("$ ")]

    return run


@pytest.mark.parametrize("action", ["start", "stop", "status", "watch", "unrecord", "log"])
def test_an_action_runs_the_script_of_this_checkout(dry, action):
    assert dry(action) == (0, [f"env REPO={REPO} {SCRIPT} {action}"])


def test_start_takes_the_input_and_record_a_name(dry):
    assert dry("start", "input=none") == (0, [f"env REPO={REPO} INPUT=none {SCRIPT} start"])
    assert dry("record", "bench") == (0, [f"env REPO={REPO} {SCRIPT} record bench"])


@pytest.mark.parametrize("part", ["boards", "loops"])
def test_start_takes_the_part_of_the_stack(dry, part):
    assert dry("start", part) == (0, [f"env REPO={REPO} {SCRIPT} start {part}"])


def test_joy_starts_the_joystick_with_the_files_of_the_real_rover(dry):
    code, lines = dry("joy")
    assert code == 0 and len(lines) == 1
    command = lines[0]
    assert command.startswith("ros2 launch rover_teleop teleop.launch.py input:=joy params:=")
    assert str(REPO / "configs/mobility/parameters/hardware.yaml") in command
    assert command.endswith(" brake:=false")  # rover.sh runs the brake on the rover


def test_an_unknown_action_is_refused(dry):
    assert dry("fly")[0] != 0


def test_the_script_gives_ros2_launch_no_argument_without_a_value():
    """ros2 launch refuses `name:=`: the full start then has no CAN buses and no boards."""
    text = (REPO / "tools/pi/rover.sh").read_text("utf-8")
    starts = [
        line.split("#")[0] for line in text.splitlines() if line.lstrip().startswith("launch ")
    ]
    assert starts and not [w for line in starts for w in line.split() if w.endswith(":=")]


@pytest.mark.parametrize("arguments", ["", " boards:=fr"])
def test_the_script_finds_a_launch_with_and_without_arguments(arguments):
    """A launch it does not find would start a second time."""
    text = (REPO / "tools/pi/rover.sh").read_text("utf-8")
    running = next(line for line in text.splitlines() if line.startswith("running() "))
    name = f"rover_{uuid.uuid4().hex}"
    look = f"{running}\nrunning {name} x.launch.py"
    words = f"ros2 launch {name} x.launch.py{arguments}".split()
    program = subprocess.Popen(["python3", "-c", "input()", *words], stdin=subprocess.PIPE)
    try:
        assert subprocess.run(["bash", "-c", look]).returncode == 0
    finally:
        program.stdin.close()
        program.wait()
