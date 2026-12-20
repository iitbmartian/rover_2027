"""rover up: the Pi's state, the steps of each button, one job at a time and the API's guards."""

import json
import subprocess
import sys
import threading
import urllib.error
import urllib.request
import uuid
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from rover_up import Services
from up.api import ApiServer, Routes
from up.controller import Controller
from up.jobs import Busy, JobRunner
from up.pi_link import LinkError, PiLink, PiState

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
VALUES = yaml.safe_load((REPO / "tools" / "config.yaml").read_text())["up"]["server"]
VALUES["pi_repo"] = "~/rover"
PARTS = tuple(VALUES["parts"])
PAGE = "http://localhost:5173"


# -- the link ----------------------------------------------------------------------------------
def test_the_probe_lines_become_a_state():
    text = "can can0=up\ncan can1=missing\npart hardware=yes\npart mobility=no\nloops=no\n"
    state = PiLink.parse(text + "own_joystick=no\nrecording=yes\n")
    assert state.can == {"can0": "up", "can1": "missing"}
    assert state.parts == {"hardware": True, "mobility": False}
    assert state.recording and not state.loops and not state.drives


def test_the_probe_script_runs_and_does_not_find_itself():
    link = PiLink("pi@x", VALUES)
    done = subprocess.run(
        ["bash", "-c", link._probe_script()], capture_output=True, text=True, check=True
    )
    state = PiLink.parse(done.stdout)
    assert set(state.can) == set(VALUES["can"]) and set(state.parts) == set(PARTS)
    assert not any(state.parts.values())


@pytest.mark.parametrize("arguments", ["", " boards:=fr"])
def test_the_probe_finds_a_launch_with_and_without_arguments(arguments):
    """Mobility starts without arguments: the page would show it as stopped."""
    name = f"rover_{uuid.uuid4().hex}"
    link = PiLink("pi@x", {**VALUES, "parts": {"mobility": f"{name} x.launch.py"}})
    words = f"ros2 launch {name} x.launch.py{arguments}".split()
    program = subprocess.Popen(["python3", "-c", "input()", *words], stdin=subprocess.PIPE)
    try:
        done = subprocess.run(["bash", "-c", link._probe_script()], capture_output=True, text=True)
        assert PiLink.parse(done.stdout).parts == {"mobility": True}
    finally:
        program.stdin.close()
        program.wait()


def test_a_failed_ssh_is_a_state_with_its_words():
    failed = SimpleNamespace(returncode=255, stdout="", stderr="Permission denied (publickey).\n")
    state = PiLink("pi@x", VALUES, run=lambda *a, **k: failed).probe()
    assert not state.reachable and "Permission denied" in state.problem


@pytest.mark.parametrize("host", ["-oProxyCommand=x", "pi@-x", "a b", "", "pi@x;ls"])
def test_an_address_that_is_not_one_is_refused(host):
    with pytest.raises(LinkError):
        PiLink(host, VALUES)


# -- a saved file --------------------------------------------------------------------------------
@pytest.fixture
def checkout(tmp_path):
    """A PiLink whose Pi is a folder here: the script runs in bash instead of over SSH."""
    (tmp_path / "configs").mkdir()
    link = PiLink("pi@x", {**VALUES, "pi_repo": str(tmp_path)})
    link.ssh = lambda script: ["bash", "-c", script]
    return link, tmp_path / "configs/loops.yaml"


BEFORE = "kp: 1.0\nki: 2.0\nkd: 3.0\nrate: 50\n"


def test_a_save_replaces_the_file_of_the_pi(checkout):
    link, file = checkout
    file.write_text(BEFORE)
    after = BEFORE.replace("1.0", "1.5")
    assert link.store("configs/loops.yaml", BEFORE, after) == "" and file.read_text() == after


def test_a_pi_with_other_values_keeps_them_and_gets_the_saved_one(checkout):
    link, file = checkout
    file.write_text(BEFORE.replace("50", "100"))  # tuned on the Pi
    assert link.store("configs/loops.yaml", BEFORE, BEFORE.replace("1.0", "1.5")) == ""
    assert file.read_text() == BEFORE.replace("50", "100").replace("1.0", "1.5")


def test_the_same_value_changed_on_both_sides_is_left_alone_and_said(checkout):
    link, file = checkout
    theirs = BEFORE.replace("1.0", "9.0")
    file.write_text(theirs)
    assert "rover sync" in link.store("configs/loops.yaml", BEFORE, BEFORE.replace("1.0", "1.5"))
    assert file.read_text() == theirs


def test_a_pi_that_does_not_answer_is_said():
    failed = SimpleNamespace(returncode=255, stdout="", stderr="no route")
    link = PiLink("pi@x", VALUES, run=lambda *a, **k: failed)
    assert link.store("configs/loops.yaml", "a", "b") == "no answer from pi@x"


# -- the buttons -------------------------------------------------------------------------------
class FakePi:
    """Acts like rover.sh; keeps what it was asked."""

    def __init__(self, running=(), loops=False, can0="up", brake=True):
        self.running, self.loops, self.can0, self.brake = set(running), loops, can0, brake
        self.can_fixable, self.asked, self.deaf = False, [], False

    def probe(self):
        parts = {p: p in self.running for p in PARTS}
        return PiState(True, "", {"can0": self.can0, "can1": "up"}, parts, self.loops)

    def command(self, script, say):
        self.asked.append("can")
        self.can0 = "up" if self.can_fixable else self.can0
        return 0

    def script(self, words, say, arm=True):
        self.asked.append(" ".join(words) + ("" if arm else " without the arm"))
        if words[0] == "stop" and not self.deaf:
            self.running, self.loops = set(), False
        if words == ["start", "health"]:
            self.running.add("health")
        elif words[0] == "start":
            self.running |= set(PARTS[:1] if words[1] == "boards" else PARTS)
            self.loops = words[1] == "loops"
        return 0


class FakeJoystick:
    def __init__(self):
        self.running, self.history = False, []

    def start(self, settle=0.0):
        self.running = True
        self.history.append("start")

    def stop(self):
        self.running = False
        self.history.append("stop")


def press(pi, button, joystick=None, halt=None):
    joystick, said = joystick or FakeJoystick(), []
    controller = Controller(
        pi,
        joystick,
        halt or (lambda: None),
        lambda: None,
        "rover-can.service",
        lambda: pi.brake,
        sleep=lambda s: None,
    )
    controller.actions[button](said.append)
    return joystick, said


def test_full_starts_the_stack_then_the_joystick():
    pi = FakePi()
    joystick, _ = press(pi, "full")
    assert pi.asked == ["start full"] and joystick.running


def test_the_arm_can_be_left_out():
    pi = FakePi()
    press(pi, "full_wheels")
    assert pi.asked == ["start full without the arm"]


def test_full_on_a_running_stack_leaves_it_alone_and_only_adds_the_joystick():
    pi = FakePi(running=PARTS)
    joystick, _ = press(pi, "full")
    assert pi.asked == [] and joystick.running


def test_full_adds_the_health_to_a_stack_that_runs_without_it_and_touches_nothing_else():
    pi = FakePi(running=("hardware", "teleop", "mobility"))
    press(pi, "full")
    assert pi.asked == ["start health"]


def test_a_stack_whose_teleop_and_brake_are_gone_is_started_again():
    pi = FakePi(running=("hardware", "mobility", "health"))
    press(pi, "full")
    assert pi.asked == ["start full"]


@pytest.mark.parametrize("button", ["full", "bench", "bench_loops", "stop"])
def test_every_start_and_stop_ends_what_the_bench_runs_first(button):
    pi, order = FakePi(), []
    press(pi, button, halt=lambda: order.append(list(pi.asked)))
    assert order == [[]]  # before anything was asked of the Pi


def test_the_bench_stops_the_drive_and_the_joystick_and_starts_the_boards_alone():
    pi, joystick = FakePi(running=PARTS), FakeJoystick()
    joystick.start()
    press(pi, "bench", joystick)
    assert pi.asked == ["stop", "start boards"] and not joystick.running


def test_no_joystick_without_a_brake():
    joystick = FakeJoystick()
    with pytest.raises(LinkError, match="brake"):
        press(FakePi(brake=False), "full", joystick)
    assert not joystick.running


def test_a_board_is_restarted_on_the_pi_and_an_odd_name_is_not():
    asked = []
    link = SimpleNamespace(in_checkout=lambda words, say: asked.append(words) or 0, script=None)
    controller = Controller(link, None, None, None, "", None)
    controller.can("restart", "fr")(print)
    controller.can("restart", None)(print)
    assert asked == ["tools/rover can restart fr", "tools/rover can restart"]
    for verb, board in (("restart", "fr; reboot"), ("erase", "fr"), ("stop", "-x")):
        with pytest.raises(ValueError):
            controller.can(verb, board)


def test_parts_that_start_by_any_hand_give_the_page_a_new_bridge():
    refreshed = []
    services = Services(None, None, None, None, None, None, {}, lambda: refreshed.append(1))
    off, on = PiState(True, parts={"a": False}), PiState(True, parts={"a": True})
    services._follow(off, on, 100.0)
    services._follow(on, on, 104.0)
    assert refreshed == []  # its nodes are still coming up
    services._follow(on, on, 109.0)
    services._follow(on, on, 120.0)
    assert refreshed == [1]


def test_the_clock_of_the_pi_is_compared():
    assert PiLink.parse("clock=1000\n", now=1060.0).clock_behind == 60.0


def test_can_that_is_down_is_brought_up_or_named():
    pi = FakePi(can0="down")
    with pytest.raises(LinkError, match="rover up --setup"):
        press(pi, "full")
    pi.can_fixable = True
    press(pi, "full")
    assert pi.asked == ["can", "can", "start full"]


# -- jobs --------------------------------------------------------------------------------------
def test_one_job_at_a_time_and_a_failure_is_said():
    jobs, go = JobRunner(), threading.Event()
    jobs.start("a", lambda say: go.wait(5))
    with pytest.raises(Busy):
        jobs.start("b", lambda say: None)
    go.set()
    jobs.wait(5)
    assert jobs.view()["ok"] is True

    def fail(say):
        raise LinkError("no power")

    jobs.start("c", fail)
    jobs.wait(5)
    assert jobs.view()["ok"] is False and jobs.view()["lines"] == ["FAILED: no power"]


# -- the API -----------------------------------------------------------------------------------
@pytest.fixture
def api():
    calls = []

    def act(action):
        if action == "busy":
            raise Busy("'full' is still running")
        calls.append(action)

    services = SimpleNamespace(
        state=lambda: {"host": "pi"}, act=act, brake=lambda engage: "done", calls=calls
    )
    server = ApiServer(0, "secret", (PAGE,), Routes(services))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def ask(path, body=None, **headers):
        sent = {"X-Rover-Token": "secret", "Origin": PAGE, **headers}
        request = urllib.request.Request(
            f"http://127.0.0.1:{server.server_address[1]}{path}",
            None if body is None else json.dumps(body).encode(),
            {k.replace("_", "-"): v for k, v in sent.items()},
        )
        try:
            with urllib.request.urlopen(request, timeout=5) as reply:
                return reply.status, json.load(reply)
        except urllib.error.HTTPError as error:
            return error.code, json.load(error)

    yield SimpleNamespace(ask=ask, calls=calls, address=server.server_address)
    server.shutdown()
    server.server_close()


def test_the_page_with_the_token_is_answered(api):
    assert api.ask("/api/state") == (200, {"host": "pi"})
    assert api.ask("/api/action", {"action": "full"}) == (200, {}) and api.calls == ["full"]


@pytest.mark.parametrize(
    "headers",
    [{"X_Rover_Token": "guess"}, {"Origin": "http://evil.example"}, {"Host": "evil.example"}],
)
def test_another_page_moves_nothing(api, headers):
    code, _ = api.ask("/api/action", {"action": "full"}, **headers)
    assert code in (401, 403) and api.calls == []


def test_it_listens_on_this_laptop_only(api):
    assert api.address[0] == "127.0.0.1"


def test_refusals_carry_their_reason(api):
    assert api.ask("/api/action", {"action": "busy"}) == (409, {"error": "'full' is still running"})
    assert api.ask("/api/brake", {"engage": "yes"})[0] == 400
    assert api.ask("/api/nothing")[0] == 404
