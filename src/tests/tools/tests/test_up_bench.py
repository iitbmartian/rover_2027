"""The bench behind the dashboard: what it sends, refuses, and when it stops by itself. No ROS."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from bench.bench_commands import DutyLimits, DutySchedule, SetpointBook, SetpointLimits
from bench.wheel_book import WheelBook, WheelText
from up.bench_session import DUTY, LOOPS, BenchSession, BenchTimes

pytestmark = pytest.mark.unit
NAN = math.nan


class FakeNode:
    def __init__(self, now):
        self.book = WheelBook(("br", "fl"))
        self.book.take_state("br", 0.1, 0.0, NAN, NAN, 1, now)
        self.brake, self.brake_answer, self.busy = None, "", ""
        self.duties, self.setpoints, self.brakes = [], [], []

    def duty_blocker(self):
        return self.busy

    setpoint_blocker = duty_blocker

    def send_duties(self, duties):
        self.duties.append(duties)

    def send_setpoints(self, names, position, velocity):
        self.setpoints.append(names)

    def request_brake(self, engage):
        self.brakes.append(engage)


class Bench:
    """A session with a clock that a test moves."""

    def __init__(self):
        self.now, self.nodes, self.dropped = 100.0, [], []
        self.session = BenchSession(
            ("br", "fl"),
            DutySchedule(DutyLimits(zero_frames=3)),
            SetpointBook(SetpointLimits(1.5, 4.0)),
            self._make,
            self.dropped.append,
            WheelText.lines,
            BenchTimes(),
            lambda: self.now,
        )

    def _make(self):
        self.nodes.append(FakeNode(self.now))
        return self.nodes[-1]

    @property
    def node(self):
        return self.nodes[-1]

    def open(self, mode):
        self.session.poll(mode)
        self.run(2.1, mode)
        self.node.book.take_state("br", 0.1, 0.0, NAN, NAN, 1, self.now)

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
    bench.session.start_duty("br", 0.2, 0.0, 5.0)
    bench.run(2.0, DUTY)
    assert bench.node.duties[-1] == {"br": (0.2, 0.0)}


def test_the_motors_stop_a_second_after_the_page_goes_and_no_brake_is_asked(bench):
    bench.open(DUTY)
    bench.session.start_duty("br", 0.2, 0.0, 60.0)
    bench.run(1.5)
    assert bench.node.duties[-1] == {"br": (0.0, 0.0)} and bench.node.brakes == []
    bench.run(10.0)
    assert bench.dropped == [bench.node] and not bench.session.open


def test_setpoints_end_with_the_page_and_no_brake_is_asked(bench):
    bench.open(LOOPS)
    bench.session.set_point("br", 10.0, None)
    bench.run(0.5, LOOPS)
    assert bench.node.setpoints[-1] == ["br_steer", "br_drive"]
    bench.run(1.5)
    sent = len(bench.node.setpoints)
    bench.run(1.0)
    assert len(bench.node.setpoints) == sent and bench.node.brakes == []


def test_stop_all_stops_every_wheel_and_leaves_the_brake_to_the_person(bench):
    bench.open(LOOPS)
    bench.node.brake = False
    bench.session.set_point("br", 10.0, None)
    bench.session.stop_all()
    assert bench.session.poll(LOOPS)["wheels"]["br"]["active"] is False
    assert bench.node.brakes == []


def test_changing_the_mode_stops_the_run(bench):
    bench.open(DUTY)
    bench.session.start_duty("br", 0.2, 0.0, 60.0)
    assert bench.session.poll(LOOPS)["wheels"]["br"]["active"] is False
    bench.run(0.2, LOOPS)
    assert bench.node.duties[-1] == {"br": (0.0, 0.0)} and bench.node.setpoints == []


def test_nothing_starts_before_the_node_knows_who_else_sends(bench):
    bench.session.poll(DUTY)
    with pytest.raises(ValueError, match="looking for"):
        bench.session.start_duty("br", 0.2, 0.0, 1.0)


def test_another_sender_stops_a_run_and_refuses_the_next(bench):
    bench.open(DUTY)
    bench.session.start_duty("br", 0.2, 0.0, 60.0)
    bench.node.busy = "another node sends the duty"
    bench.run(0.2, DUTY)
    assert bench.node.duties[-1] == {"br": (0.0, 0.0)}
    with pytest.raises(ValueError, match="another node"):
        bench.session.start_duty("br", 0.2, 0.0, 1.0)


def test_the_brake_stops_a_duty_run(bench):
    bench.open(DUTY)
    bench.session.start_duty("br", 0.2, 0.0, 60.0)
    bench.node.brake = True
    bench.run(0.2, DUTY)
    assert bench.node.duties[-1] == {"br": (0.0, 0.0)}
    with pytest.raises(ValueError, match="brake"):
        bench.session.start_duty("br", 0.2, 0.0, 1.0)


@pytest.mark.parametrize("values", [(0.5, 0.0, 1.0), (NAN, 0.0, 1.0), (0.1, 0.1, 6.0)])
def test_the_limits_of_the_old_window_hold(bench, values):
    bench.open(DUTY)
    with pytest.raises(ValueError):
        bench.session.start_duty("br", *values)


def test_commands_need_an_open_screen(bench):
    with pytest.raises(ValueError, match="not open"):
        bench.session.start_duty("br", 0.2, 0.0, 1.0)
