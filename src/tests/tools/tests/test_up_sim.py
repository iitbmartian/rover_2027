"""rover up --sim: a simulator in the place of the Pi, and never on the rover's ROS domain."""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from rover_up import UpApp
from up.pi_link import LinkError
from up.sim_side import SimController, SimRig

pytestmark = pytest.mark.unit
HERE, NOWHERE = Path(__file__), Path("/nowhere/js0")


class FakeProgram:
    def __init__(self, name, history, dies=False):
        self.name, self.history, self.dies, self.running = name, history, dies, False

    def start(self, settle=0.0):
        self.history.append(f"start {self.name}")
        if self.dies:
            raise RuntimeError("no such package")
        self.running = True

    def stop(self):
        if self.running:
            self.history.append(f"stop {self.name}")
        self.running = False


def rig(pad=NOWHERE, dies=False, simulator="gazebo", log=None):
    history = []
    programs = {n: FakeProgram(n, history, dies) for n in ("simulator", "health")}
    programs["simulator"].log = SimpleNamespace(
        is_file=lambda: True, read_text=lambda **_: log or "activated wheel_pid_controller"
    )
    joystick = FakeProgram("joystick", history)
    sim = SimRig(simulator, programs, FakeProgram("bag", history))
    controller = SimController(
        sim, joystick, lambda: history.append("bridge"), pad, lambda _s: None
    )
    return SimpleNamespace(sim=sim, history=history, press=controller.actions, can=controller.can)


def test_full_starts_everything_and_stop_ends_it_the_other_way_round():
    r = rig(pad=HERE)
    r.press["full"](lambda line: None)
    assert r.history == ["start simulator", "start health", "start joystick", "bridge"]
    assert r.sim.probe().parts == {"simulator": True, "health": True}
    r.history.clear()
    r.press["stop"](lambda line: None)
    assert r.history == ["stop joystick", "stop health", "stop simulator"]


def test_without_a_gamepad_the_keyboard_window_is_named_and_unity_wants_play():
    r, said = rig(simulator="unity"), []
    r.press["full"](said.append)
    assert "start joystick" not in r.history
    assert any("the keys" in line for line in said) and any("Play" in line for line in said)


@pytest.mark.parametrize("log", ["Failed to activate controller : wheel", "still loading"])
def test_a_simulator_whose_wheels_cannot_move_is_not_called_ready(log):
    r = rig(log=log)
    with pytest.raises(LinkError, match="wheel motors"):
        r.press["full"](lambda line: None)
    assert "bridge" not in r.history


def test_a_simulator_that_does_not_start_is_said_with_its_reason():
    with pytest.raises(LinkError, match="no such package"):
        rig(dies=True).press["full"](lambda line: None)


@pytest.mark.parametrize("button", ["bench", "bench_loops", "check"])
def test_what_needs_the_real_boards_is_refused(button):
    r = rig()
    with pytest.raises(LinkError, match="real rover"):
        r.press[button](print)
    with pytest.raises(LinkError, match="real rover"):
        r.can("restart", "fr")(print)


def test_the_simulator_never_takes_the_domain_of_the_rover(capsys):
    app = UpApp()
    rover = app._values["domain"]
    assert app.arguments(["--sim"]).sim == "gazebo"
    assert app.arguments(["--sim", "unity"]).domain == app._values["sim_domain"] != rover
    with pytest.raises(SystemExit):
        app.arguments(["--sim", "gazebo", "--domain", str(rover)])
    with pytest.raises(SystemExit):
        app.arguments(["--sim", "unity", "--autonomy"])
