"""The bench of the dashboard and the panel: what it sends and refuses, when it stops. No ROS."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from bench.bench_commands import RunSchedule, SetpointBook, SetpointLimits
from bench.board_forms import BoardForms, Box
from up.api import Refused, Routes
from up.bench_session import DUTY, LOOPS, BenchSession, BenchTimes

pytestmark = pytest.mark.unit
NAN = math.nan
CONFIGS = Path(__file__).resolve().parents[4] / "configs"
LOOP_BOXES = (Box("angle", "deg", 86.0), Box("speed", "rad/s", 4.0))
ZERO = {"drive": 0.0, "steer": 0.0}


class FakeNode:
    frames = {"br": "frames of br", "fl": "frames of fl"}

    def __init__(self):
        self.brake, self.brake_answer, self.busy = None, "", {}
        self.loops_busy = ""
        self.sent, self.setpoints, self.brakes = [], [], []
        self.heard = True  # the board nodes have found this sender

    def lines(self, board, now):
        return [f"readings of {board}"]

    def plots(self, board, now):
        return (("angle", "deg", 5.0), ("speed", "rad/s", None))

    def angle(self, board, now):
        return 0.1

    def blocker(self, board):
        return self.busy.get(board, "")

    def setpoint_blocker(self):
        return self.loops_busy

    def listening(self, board):
        return self.heard

    def send(self, values):
        self.sent.append(values)

    def send_setpoints(self, names, position, velocity):
        self.setpoints.append(names)

    def request_brake(self, engage):
        self.brakes.append(engage)


class Bench:
    """A session with a clock that a test moves."""

    def __init__(self):
        self.now, self.nodes, self.dropped = 100.0, [], []
        forms = BoardForms.load(CONFIGS, loops=LOOP_BOXES)
        self.session = BenchSession(
            forms,
            RunSchedule(forms, zero_frames=3),
            SetpointBook(SetpointLimits(1.5, 4.0)),
            self._make,
            self.dropped.append,
            BenchTimes(),
            lambda: self.now,
        )

    def _make(self):
        self.nodes.append(FakeNode())
        return self.nodes[-1]

    @property
    def node(self):
        return self.nodes[-1]

    def open(self, mode):
        self.session.poll(mode)
        self.run(2.1, mode)

    def run(self, seconds, mode=None):
        """Tick for a time, polling like the page when a mode is given."""
        for _ in range(round(seconds / 0.05)):
            self.now += 0.05
            if mode:
                self.session.poll(mode)
            self.session.tick(self.now)


@pytest.fixture
def bench():
    return Bench()


def test_a_duty_run_is_sent_while_the_page_polls(bench):
    bench.open(DUTY)
    bench.session.run("br", {"drive": 0.2}, 5.0)
    bench.run(2.0, DUTY)
    assert bench.node.sent[-1] == {"br": {"drive": 0.2, "steer": 0.0}}


def test_the_motors_stop_a_second_after_the_page_goes_and_no_brake_is_asked(bench):
    bench.open(DUTY)
    bench.session.run("br", {"drive": 0.2}, 60.0)
    bench.run(1.5)
    assert bench.node.sent[-1] == {"br": ZERO} and bench.node.brakes == []
    bench.run(10.0)
    assert bench.dropped == [bench.node] and not bench.session.open


def test_setpoints_end_with_the_page_and_no_brake_is_asked(bench):
    bench.open(LOOPS)
    bench.session.run("br", {"angle": 10.0})
    bench.run(0.5, LOOPS)
    assert bench.node.setpoints[-1] == ["br_steer", "br_drive"]
    bench.run(1.5)
    sent = len(bench.node.setpoints)
    bench.run(1.0)
    assert len(bench.node.setpoints) == sent and bench.node.brakes == []


def test_stop_all_stops_every_wheel_and_leaves_the_brake_to_the_person(bench):
    bench.open(LOOPS)
    bench.node.brake = False
    bench.session.run("br", {"angle": 10.0})
    bench.session.stop_all()
    assert bench.session.poll(LOOPS)["boards"]["br"]["active"] is False
    assert bench.node.brakes == []


def test_changing_the_mode_stops_the_run(bench):
    bench.open(DUTY)
    bench.session.run("br", {"drive": 0.2}, 60.0)
    assert bench.session.poll(LOOPS)["boards"]["br"]["active"] is False
    bench.run(0.2, LOOPS)
    assert bench.node.sent[-1] == {"br": ZERO} and bench.node.setpoints == []


def test_nothing_starts_before_the_node_knows_who_else_sends(bench):
    bench.session.poll(DUTY)
    with pytest.raises(ValueError, match="looking for"):
        bench.session.run("br", {"drive": 0.2}, 1.0)


def test_another_sender_stops_a_run_and_refuses_the_next(bench):
    bench.open(DUTY)
    bench.session.run("br", {"drive": 0.2}, 60.0)
    bench.node.busy["br"] = "another node commands br"
    bench.run(0.2, DUTY)
    assert bench.node.sent[-1] == {"br": ZERO}
    with pytest.raises(ValueError, match="another node"):
        bench.session.run("br", {"drive": 0.2}, 1.0)


def test_the_brake_stops_a_duty_run(bench):
    bench.open(DUTY)
    bench.session.run("br", {"drive": 0.2}, 60.0)
    bench.node.brake = True
    bench.run(0.2, DUTY)
    assert bench.node.sent[-1] == {"br": ZERO}
    with pytest.raises(ValueError, match="brake"):
        bench.session.run("br", {"drive": 0.2}, 1.0)


@pytest.mark.parametrize(
    "values", [(1.01, 0.0, 1.0), (NAN, 0.0, 1.0), (0.1, 0.1, 6.0), (0.1, 0.0, None)]
)
def test_the_limits_of_the_old_window_hold(bench, values):
    bench.open(DUTY)
    with pytest.raises(ValueError):
        drive, steer, seconds = values
        bench.session.run("br", {"drive": drive, "steer": steer}, seconds)


def test_commands_need_an_open_screen(bench):
    with pytest.raises(ValueError, match="not open"):
        bench.session.run("br", {"drive": 0.2}, 1.0)


def test_a_busy_board_leaves_the_others_alone(bench):
    bench.open(DUTY)
    bench.session.run("br", {"drive": 0.2}, 60.0)
    bench.node.busy["wrist"] = "another node commands wrist (arm_boards)"
    with pytest.raises(ValueError, match="arm_boards"):
        bench.session.run("wrist", {"motor1": 0.1}, 1.0)
    bench.run(0.2, DUTY)
    state = bench.session.poll(DUTY)["boards"]
    assert state["br"]["active"] and state["wrist"]["blocker"].endswith("(arm_boards)")


def test_every_board_gives_its_form(bench):
    bench.open(DUTY)
    boards = bench.session.poll(DUTY)["boards"]
    assert list(boards) == ["fl", "fr", "bl", "br", "wrist", "base", "shoulder", "elbow"]
    assert [b["name"] for b in boards["wrist"]["boxes"]] == ["motor1", "motor2"]
    assert boards["shoulder"]["boxes"] == [
        {"name": "speed", "unit": "turn/s", "max": 0.5, "default": 0.2}
    ]
    assert boards["fl"]["loops"] and not boards["elbow"]["loops"]


def test_the_loops_mode_changes_only_the_boards_with_loops(bench):
    bench.open(LOOPS)
    boards = bench.session.poll(LOOPS)["boards"]
    assert [b["name"] for b in boards["fl"]["boxes"]] == ["angle", "speed"]
    assert not boards["fl"]["timed"] and boards["wrist"]["timed"]
    bench.session.run("wrist", {"motor1": 0.1}, 1.0)
    bench.session.run("br", {"angle": 10.0, "speed": 1.0})
    bench.run(0.2, LOOPS)
    assert bench.node.sent[-1] == {"wrist": {"motor1": 0.1, "motor2": 0.0}}
    plots = bench.session.poll(LOOPS)["boards"]["br"]["plots"]
    assert plots[0] == {"name": "angle", "unit": "deg", "value": 5.0, "target": pytest.approx(10.0)}
    with pytest.raises(ValueError, match="an angle and a speed"):
        bench.session.run("br", {"drive": 0.1})


def test_only_a_wheel_answers_a_sensor_check(bench):
    bench.open(DUTY)
    asked = []
    bench.session.check("br", lambda frames, answer: asked.append(frames))
    assert asked == ["frames of br"]
    with pytest.raises(ValueError, match="only a wheel"):
        bench.session.check("wrist", lambda frames, answer: None)


def test_leaving_sends_the_zeros_of_every_board(bench):
    bench.open(DUTY)
    bench.session.run("base", {"motor1": 0.1}, 2.0)
    bench.session.run("elbow", {"speed": 0.1}, 2.0)
    bench.session.shut()
    assert bench.nodes[0].sent[-1] == {
        "base": {"motor1": 0.0, "motor2": 0.0},
        "elbow": {"speed": 0.0},
    }
    assert bench.dropped == [bench.nodes[0]]


def test_the_page_runs_and_stops_a_board_through_one_path(bench):
    bench.open(DUTY)
    routes = Routes(SimpleNamespace(bench=lambda: bench.session))
    body = {"board": "wrist", "values": {"motor1": 0.1}, "seconds": 1}
    routes.answer("POST", "/api/bench/run", {}, body)
    assert routes.answer("GET", "/api/bench", {"mode": DUTY}, {})["boards"]["wrist"]["active"]
    routes.answer("POST", "/api/bench/stop", {}, {"board": None})
    assert not bench.session.poll(DUTY)["boards"]["wrist"]["active"]
    for wrong in ({"values": {"motor1": "0.1"}}, {"values": None}, {"board": "nose"}):
        with pytest.raises(Refused):
            routes.answer("POST", "/api/bench/run", {}, {**body, **wrong})


def words(bench, board, page="web"):
    return bench.session.poll(DUTY, page)["boards"][board]["lines"][-1]


def test_the_seconds_of_a_run_count_from_when_the_board_listens(bench):
    bench.open(DUTY)
    bench.node.heard = False
    bench.session.run("br", {"drive": 0.2}, 0.5)
    bench.run(1.0, DUTY)
    bench.node.heard = True
    bench.node.sent.clear()
    bench.run(0.4, DUTY)
    assert bench.node.sent and all(
        s == {"br": {"drive": 0.2, "steer": 0.0}} for s in bench.node.sent
    )
    bench.run(0.3, DUTY)
    assert not bench.session.poll(DUTY)["boards"]["br"]["active"]


def test_a_run_that_no_board_hears_ends_and_says_so(bench):
    bench.open(DUTY)
    bench.node.heard = False
    bench.session.run("br", {"drive": 0.2}, 1.0)
    bench.run(3.5, DUTY)
    assert "br does not listen" in words(bench, "br")


def test_a_run_that_was_cut_short_says_why(bench):
    bench.open(DUTY)
    bench.session.run("br", {"drive": 0.2}, 60.0)
    bench.node.busy["br"] = "another node commands br"
    bench.run(0.2, DUTY)
    assert words(bench, "br") == "running   nothing (stopped: another node commands br)"


def test_the_dashboard_and_the_panel_run_boards_side_by_side(bench):
    bench.open(DUTY)
    bench.session.poll(LOOPS, "panel")
    bench.session.run("br", {"drive": 0.2}, 5.0)
    bench.session.run("fl", {"angle": 10.0}, page="panel")
    bench.session.poll(LOOPS, "panel")
    bench.run(0.1, DUTY)
    assert bench.node.sent[-1] == {"br": {"drive": 0.2, "steer": 0.0}}
    assert bench.node.setpoints[-1] == ["fl_steer", "fl_drive"]
    with pytest.raises(ValueError, match="the panel runs fl"):
        bench.session.run("fl", {"drive": 0.2}, 1.0)


def test_a_page_that_goes_silent_stops_its_own_boards_only(bench):
    bench.open(DUTY)
    bench.session.poll(LOOPS, "panel")
    bench.session.run("fl", {"angle": 10.0}, page="panel")
    bench.session.run("br", {"drive": 0.2}, 5.0)
    bench.run(1.5, DUTY)  # the dashboard still polls, the panel does not
    boards = bench.session.poll(DUTY)["boards"]
    assert boards["br"]["active"] and not boards["fl"]["active"]


def test_leaving_a_page_stops_its_boards_and_keeps_the_bench(bench):
    bench.open(DUTY)
    bench.session.poll(DUTY, "panel")
    bench.session.run("fl", {"drive": 0.2}, 5.0, "panel")
    bench.session.run("br", {"drive": 0.2}, 5.0)
    bench.session.leave("panel")
    boards = bench.session.poll(DUTY)["boards"]
    assert boards["br"]["active"] and not boards["fl"]["active"] and bench.session.open


def test_anyone_may_stop_any_board(bench):
    bench.open(DUTY)
    bench.session.run("br", {"drive": 0.2}, 5.0)
    bench.session.poll(DUTY, "panel")
    bench.session.stop("br")
    assert not bench.session.poll(DUTY)["boards"]["br"]["active"]


def test_the_server_keeps_the_pages_apart(bench):
    bench.open(DUTY)
    routes = Routes(SimpleNamespace(bench=lambda: bench.session))
    routes.answer("GET", "/api/bench", {"mode": LOOPS, "page": "panel"}, {})
    body = {"board": "fl", "values": {"angle": 5}, "seconds": None, "page": "panel"}
    routes.answer("POST", "/api/bench/run", {}, body)
    routes.answer("POST", "/api/bench/leave", {}, {"page": "panel"})
    assert not bench.session.poll(DUTY)["boards"]["fl"]["active"]
