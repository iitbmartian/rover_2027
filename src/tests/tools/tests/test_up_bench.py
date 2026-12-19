"""The bench of the dashboard and the panel: a client of the bench node's bench/run. No ROS."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from bench.board_forms import BoardForms
from up.api import Refused, Routes
from up.bench_session import BenchGoal, BenchSession, BenchTimes

pytestmark = pytest.mark.unit
NAN = math.nan
CONFIGS = Path(__file__).resolve().parents[4] / "configs"
PI_TOOLS = CONFIGS.parent / "tools" / "pi"


class FakeRun:
    """One goal sent: the test answers for the node."""

    def __init__(self, goal, on_feedback, on_result):
        self.goal, self.feedback, self.result = goal, on_feedback, on_result
        self.cancelled = False

    def cancel(self):
        self.cancelled = True


class FakeLink:
    """Keeps what the session asks of the bench node."""

    def __init__(self):
        self.missing, self.runs, self.stops, self.checks = "", [], 0, []

    def problem(self):
        return self.missing

    def send(self, goal, on_feedback, on_result):
        self.runs.append(FakeRun(goal, on_feedback, on_result))
        return self.runs[-1]

    def stop_all(self):
        self.stops += 1

    def lines(self, board, now):
        return [f"readings of {board}"]

    def plots(self, board, now):
        return (("motor1.magnet", "count", 2048), ("motor2.encoder", "count", None))

    def take_check(self, board, check, now, problem=""):
        self.checks.append((board, check, problem))


class Bench:
    """A session with a clock that a test moves."""

    def __init__(self, max_duty=None):
        self.now, self.links, self.dropped, self.brake = 100.0, [], [], None
        forms = BoardForms.load(CONFIGS, max_duty)
        self.session = BenchSession(
            forms, self._make, self.dropped.append, lambda: self.brake, BenchTimes(), self.clock
        )

    def clock(self):
        return self.now

    def _make(self):
        self.links.append(FakeLink())
        return self.links[-1]

    @property
    def link(self):
        return self.links[-1]

    def wait(self, seconds, poll=False):
        """Tick for a time, polling like the page when asked."""
        for _ in range(round(seconds / 0.05)):
            self.now += 0.05
            if poll:
                self.session.poll()
            self.session.tick(self.now)


def numbers(goal):
    """The goal as a dict, NaN (not sent) as None, so it compares."""
    return {k: None if isinstance(v, float) and math.isnan(v) else v for k, v in vars(goal).items()}


@pytest.fixture
def bench():
    bench = Bench()
    bench.session.poll()
    return bench


def test_a_run_sends_one_goal_with_the_duties_as_typed(bench):
    bench.session.run("br", {"motor1": -0.3, "motor2": 0.25}, 2.0)
    assert numbers(bench.link.runs[-1].goal) == {
        "board": "br",
        "motor1_duty": -0.3,
        "motor2_duty": 0.25,
        "input_velocity": None,
        "seconds": 2.0,
    }


def test_a_box_left_out_is_zero_and_a_field_of_another_class_is_not_sent(bench):
    bench.session.run("br", {"motor2": 0.2}, 1.0)
    bench.session.run("elbow", {"input_velocity": -0.1}, 1.0)
    wheel, axis = (numbers(r.goal) for r in bench.link.runs)
    assert (wheel["motor1_duty"], wheel["input_velocity"]) == (0.0, None)
    assert (axis["motor1_duty"], axis["motor2_duty"], axis["input_velocity"]) == (None, None, -0.1)


def test_the_feedback_shows_the_time_left_and_who_commands_the_board(bench):
    bench.session.run("br", {"motor2": 0.2}, 2.0)
    bench.link.runs[-1].feedback(1.25, "bench")
    board = bench.session.poll()["boards"]["br"]
    assert board["active"] and board["remaining"] == 1.25 and board["source"] == "bench"


@pytest.mark.parametrize(
    "outcome, reason, words",
    [
        ("finished", "", "finished"),
        ("stopped", "", "stopped"),
        ("refused", "motor2 is at most 0.2 duty", "refused: motor2 is at most 0.2 duty"),
    ],
)
def test_the_result_ends_the_run_and_says_how(bench, outcome, reason, words):
    bench.session.run("wrist", {"motor2": 0.1}, 1.0)
    bench.link.runs[-1].result(outcome, reason)
    board = bench.session.poll()["boards"]["wrist"]
    assert not board["active"] and board["outcome"] == words and board["remaining"] == 0.0


def test_a_stop_cancels_the_goal(bench):
    bench.session.run("br", {"motor2": 0.2}, 60.0)
    bench.session.stop("br")
    assert bench.link.runs[-1].cancelled
    assert not bench.session.poll()["boards"]["br"]["active"]


def test_a_new_run_of_a_running_board_cancels_the_old_goal(bench):
    bench.session.run("br", {"motor2": 0.2}, 60.0)
    bench.session.run("br", {"motor2": 0.1}, 60.0)
    first, second = bench.link.runs
    assert first.cancelled and not second.cancelled
    first.result("stopped", "")  # late: the newer run stays
    assert bench.session.poll()["boards"]["br"]["active"]


def test_stop_all_cancels_every_goal_and_asks_the_node_to_stop_every_board(bench):
    bench.session.run("br", {"motor1": 0.1}, 1.0)
    bench.session.run("wrist", {"motor2": 0.1}, 1.0)
    bench.session.stop_all()
    assert all(r.cancelled for r in bench.link.runs) and bench.link.stops == 1
    boards = bench.session.poll()["boards"]
    assert not boards["br"]["active"] and not boards["wrist"]["active"]


def test_the_goals_stop_a_second_after_the_page_goes(bench):
    bench.session.run("br", {"motor2": 0.2}, 60.0)
    bench.wait(0.5)
    assert not bench.link.runs[-1].cancelled
    bench.wait(1.0)
    assert bench.link.runs[-1].cancelled and bench.link.stops == 0
    link = bench.link
    bench.wait(10.0)
    assert bench.dropped == [link] and not bench.session.open


def test_without_the_bench_node_nothing_is_sent_and_the_page_says_why(bench):
    bench.link.missing = "the bench node is not running"
    assert bench.session.poll()["blocker"] == "the bench node is not running"
    with pytest.raises(ValueError, match="not running"):
        bench.session.run("br", {"motor2": 0.2}, 1.0)
    assert bench.link.runs == []


@pytest.mark.parametrize(
    "board, values, seconds, words",
    [
        ("nose", {"motor1": 0.1}, 1.0, "no board nose"),
        ("br", {"drive": 0.1}, 1.0, "br has no drive"),
        ("br", {"motor1": NAN}, 1.0, "motor1 is not a number"),
        ("br", {"motor1": 0.1}, None, "seconds is not a number"),
    ],
)
def test_a_goal_the_node_cannot_read_is_refused_here(bench, board, values, seconds, words):
    with pytest.raises(ValueError, match=words):
        bench.session.run(board, values, seconds)


def test_the_max_duty_of_the_command_line_caps_here_what_the_node_allows():
    bench = Bench(max_duty=0.3)
    bench.session.poll()
    with pytest.raises(ValueError, match=r"at most 0\.3 duty"):
        bench.session.run("br", {"motor1": 0.5}, 1.0)


def test_commands_need_an_open_screen():
    bench = Bench()
    with pytest.raises(ValueError, match="not open"):
        bench.session.run("br", {"motor2": 0.2}, 1.0)


def test_every_board_gives_its_raw_form_and_the_brake(bench):
    bench.brake = True
    poll = bench.session.poll()
    boards = poll["boards"]
    assert poll["brake"] is True and poll["blocker"] == ""
    assert list(boards) == ["fl", "fr", "bl", "br", "wrist", "base", "shoulder", "elbow"]
    assert [b["name"] for b in boards["br"]["boxes"]] == ["motor1", "motor2"]
    assert boards["shoulder"]["boxes"] == [
        {"name": "input_velocity", "unit": "turn/s", "max": 0.5, "default": 0.2}
    ]
    assert boards["br"]["plots"][0] == {"name": "motor1.magnet", "unit": "count", "value": 2048}
    assert boards["br"]["checks"] and not boards["elbow"]["checks"]
    assert set(boards["br"]) == {
        "lines", "active", "remaining", "source", "outcome", "checks", "seconds", "boxes", "plots",
    }  # fmt: skip


def test_a_wheel_board_is_asked_at_its_check_id_and_others_refuse(bench):
    asked = []
    bench.session.check("br", lambda can_id, answer: asked.append(can_id) or answer("ok", ""))
    assert asked == [0x063] and bench.link.checks == [("br", "ok", "")]
    with pytest.raises(ValueError, match="no sensor check"):
        bench.session.check("wrist", lambda can_id, answer: None)


def test_leaving_stops_every_board_and_drops_the_link(bench):
    bench.session.run("base", {"motor1": 0.1}, 2.0)
    link = bench.link
    bench.session.shut()
    assert link.runs[-1].cancelled and link.stops == 1 and bench.dropped == [link]


def test_the_goal_has_the_fields_of_bench_run():
    action = CONFIGS.parent / "src/interfaces/rover_msgs/action/BenchRun.action"
    if not action.exists():
        pytest.skip("rover_msgs has no BenchRun yet")
    goal = action.read_text(encoding="utf-8").split("---")[0]
    names = [line.split()[1] for line in goal.splitlines() if line.split() and line[0] != "#"]
    assert names == list(vars(BenchGoal("br")))


def test_the_page_runs_and_stops_a_board_through_one_path(bench):
    routes = Routes(SimpleNamespace(bench=lambda: bench.session))
    body = {"board": "wrist", "values": {"motor1": 0.1}, "seconds": 1}
    routes.answer("POST", "/api/bench/run", {}, body)
    assert routes.answer("GET", "/api/bench", {}, {})["boards"]["wrist"]["active"]
    routes.answer("POST", "/api/bench/stop", {}, {"board": None})
    assert not bench.session.poll()["boards"]["wrist"]["active"]
    for wrong in ({"values": {"motor1": "0.1"}}, {"values": None}, {"board": "nose"}):
        with pytest.raises(Refused):
            routes.answer("POST", "/api/bench/run", {}, {**body, **wrong})


def test_the_gui_bench_and_its_ros_parts_are_gone():
    for gone in ("bench_gui.py", "bench/bench_link.py", "bench/bench_commands.py"):
        assert not (PI_TOOLS / gone).exists(), gone
