"""The joystick frames and the driving script of the live stack check, on a fake rover."""

import dataclasses
import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS / "live"))
sys.path.insert(0, str(TOOLS.parents[1] / "config" / "rover_configs"))
from drive.drive_script import DriveScript  # noqa: E402
from drive.joy_pad import JoyPad  # noqa: E402
from expected_stack import ExpectedStack  # noqa: E402
from rover_configs import ConfigFiles  # noqa: E402

pytestmark = pytest.mark.unit

REPO = TOOLS.parents[2]
EXPECTED = ExpectedStack.load(TOOLS / "live" / "live_stack.yaml", "mock")
TELEOP = REPO / "src" / "controls" / "teleop" / "rover_teleop" / "config"
STEERING = ConfigFiles().path("mobility/nodes/steering.yaml")


# The layout the script is checked with: a dead man held to drive (the F310 file has none).
CLASSIC = {"deadman": 4, "brake": 1, "mode": 0, "context": 7, "scale_up": 5, "scale_down": -1}


def f310():
    return JoyPad.load(TELEOP / "devices" / "xbox.yaml", STEERING)


def pad():
    return dataclasses.replace(f310(), buttons=CLASSIC, deadman=True)


def test_the_mapping_comes_from_the_teleop_files(tmp_path):
    device = tmp_path / "pad.yaml"
    device.write_text(
        "teleop_joy:\n  ros__parameters:\n    axis_vx: 2\n    invert_vx: true\n"
        "    button_deadman: 6\n    button_brake: 3\n    button_mode: 1\n"
    )
    found = JoyPad.load(device, STEERING)
    frame = found.frame(stick=0.5, held=("deadman",))
    assert frame.axes[2] == -0.5
    assert frame.buttons[6] == 1 and sum(frame.buttons) == 1


def test_a_neutral_frame_holds_nothing():
    frame = pad().frame()
    assert not any(frame.axes) and not any(frame.buttons)


def test_the_next_mode_wraps_around():
    assert pad().next_mode("ackermann") == "crab"
    assert pad().next_mode("explicit") == "ackermann"


class FakeRover:
    """Behaves like a healthy stack; `faults` names what it gets wrong."""

    def __init__(self, faults=(), joy=None):
        self.faults = set(faults)
        self.joy = joy or pad()
        self.frame = self.joy.frame()
        self.stopped_by_brake = True
        self.mode = "ackermann"
        self.dead = set()
        self.log = []

    def send(self, frame):
        before, self.frame = self.frame, frame
        if "teleop" in self.dead:
            return
        if self._pressed(before, frame, "brake"):
            self.stopped_by_brake = not self.stopped_by_brake
        if self._pressed(before, frame, "mode") and "mode" not in self.faults:
            self.mode = self.joy.next_mode(self.mode)

    def _pressed(self, before, after, key):
        i = self.joy.buttons[key]
        return after.buttons[i] and not before.buttons[i]

    def _driving(self):
        held = not self.joy.deadman or self.frame.buttons[self.joy.buttons["deadman"]]
        if "deadman" in self.faults:
            held = True
        pushed = any(self.frame.axes)
        stopped = self.stopped_by_brake and "brake" not in self.faults
        teleop = "teleop" not in self.dead or "orphan" in self.faults
        return held and pushed and not stopped and teleop

    def brake(self):
        return self.stopped_by_brake

    def steer_mode(self):
        return self.mode

    def efforts(self):
        value = 0.4 if self._driving() else 0.0
        return {w: 0.0 if w in self.faults else value for w in EXPECTED.wheels}

    def speeds(self):
        if "feedback" in self.faults:
            return {}
        value = 3.0 if self._driving() else 0.0
        return {w: value for w in EXPECTED.wheels}

    def request_brake(self, on):
        self.stopped_by_brake = on
        self.log.append(("request", on))

    def kill(self, name):
        self.dead.add(name)
        if name == "brake":  # it respawns released, or engaged with the "latching" fault
            self.stopped_by_brake = "latching" in self.faults
            self.dead.discard("brake")

    def wait(self, condition, timeout):
        return bool(condition())

    def pause(self, seconds):
        pass


def run(rover, kill=True):
    return DriveScript(rover, pad(), EXPECTED).run(kill=kill)


def failed(results):
    return [r.name for r in results if not r.passed]


def test_a_healthy_stack_passes_every_step():
    results = run(FakeRover())
    assert failed(results) == []
    assert [r.name for r in results] == [
        "release_brake",
        "drive",
        "deadman",
        "mode",
        "brake",
        "kill_brake",
        "kill_teleop",
    ]


def test_kill_steps_are_left_out_unless_asked():
    assert [r.name for r in run(FakeRover(), kill=False)][-1] == "brake"


@pytest.mark.parametrize(
    "fault, step",
    [
        ("br", "drive"),
        ("feedback", "drive"),
        ("deadman", "deadman"),
        ("mode", "mode"),
        ("brake", "brake"),
        ("latching", "kill_brake"),
        ("orphan", "kill_teleop"),
    ],
)
def test_a_fault_fails_its_step_and_ends_the_script(fault, step):
    results = run(FakeRover([fault]))
    assert failed(results) == [step]
    assert results[-1].name == step


def test_the_script_leaves_the_rover_stopped_even_after_a_failure():
    rover = FakeRover(["deadman"])
    run(rover)
    assert rover.log[-1] == ("request", True)
    assert not any(rover.frame.buttons) and not any(rover.frame.axes)


def test_the_f310_file_has_no_dead_man_and_its_frames_hold_none():
    found = f310()
    assert not found.deadman
    assert not any(found.frame(stick=0.5, held=("deadman",)).buttons)


def test_a_pad_without_a_dead_man_skips_that_step_and_passes_the_rest():
    joy = f310()
    results = DriveScript(FakeRover(joy=joy), joy, EXPECTED).run()
    assert [r.name for r in results] == ["release_brake", "drive", "mode", "brake"]
    assert not failed(results)
