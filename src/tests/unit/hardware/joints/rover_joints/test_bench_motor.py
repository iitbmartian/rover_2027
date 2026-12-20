"""BenchMotor: one motor turned by runs of the Bench that are asked for again in time, stopped on
every path, against a Bench that answers when the test says so."""

import math
from types import SimpleNamespace

import pytest
from rover_joints.calibration.session import bench_motor
from rover_joints.calibration.session.bench_motor import BenchMotor

pytestmark = pytest.mark.unit


class Future:
    """A value that arrives when the test gives it."""

    def __init__(self):
        self._heard, self._value = [], None

    def add_done_callback(self, heard):
        self._heard.append(heard)

    def result(self):
        return self._value

    def give(self, value):
        self._value = value
        for heard in self._heard:
            heard(self)


class Handle:
    """An accepted or rejected goal."""

    def __init__(self, accepted=True):
        self.accepted, self.cancelled, self.done = accepted, False, Future()

    def get_result_async(self):
        return self.done

    def cancel_goal_async(self):
        self.cancelled = True
        self.end("stopped", "cancelled")

    def end(self, outcome, reason=""):
        result = SimpleNamespace(outcome=outcome, reason=reason)
        self.done.give(SimpleNamespace(result=result))


class Bench:
    """Stands in for rclpy's ActionClient."""

    def __init__(self, served=True):
        self.served, self.goals, self.answers = served, [], []

    def wait_for_server(self, timeout_sec):
        return self.served

    def send_goal_async(self, goal):
        self.goals.append(goal)
        self.answers.append(Future())
        return self.answers[-1]

    def accept(self, number=-1):
        handle = Handle()
        self.answers[number].give(handle)
        return handle


class Rig:
    """A BenchMotor with hold 2 s, its Bench and its clock."""

    def __init__(self, monkeypatch, served=True):
        self.bench, self.now = Bench(served), 0.0
        monkeypatch.setattr(bench_motor, "ActionClient", lambda *_: self.bench)
        monkeypatch.setattr(bench_motor.time, "sleep", self._sleep)
        self.motor = BenchMotor(None, "bench/run", hold=2.0, clock=lambda: self.now)

    def _sleep(self, seconds):
        self.now += seconds


@pytest.fixture
def rig(monkeypatch):
    return Rig(monkeypatch)


def test_a_run_turns_the_named_motor_alone(rig):
    rig.motor.start("fr", 2, 0.3)
    (goal,) = rig.bench.goals
    assert (goal.board, goal.motor1_duty, goal.motor2_duty, goal.seconds) == ("fr", 0.0, 0.3, 2.0)
    assert math.isnan(goal.input_velocity)  # a wheel has no such box


def test_a_run_is_asked_for_again_at_half_its_time_and_the_replaced_one_ends_nothing(rig):
    rig.motor.start("fr", 1, 0.3)
    first = rig.bench.accept()
    rig.now = 0.9
    assert rig.motor.step() == "" and len(rig.bench.goals) == 1
    rig.now = 1.0
    assert rig.motor.step() == "" and len(rig.bench.goals) == 2
    first.end("stopped", "a newer run of fr")
    rig.bench.accept()
    assert rig.motor.step() == "" and not first.cancelled


def test_the_bench_that_ends_the_newest_run_ends_the_motion_with_its_reason(rig):
    rig.motor.start("fr", 1, 0.3)
    rig.bench.accept().end("stopped", "the brake is engaged")
    assert rig.motor.step() == "the brake is engaged"
    rig.now = 5.0
    rig.motor.step()
    assert len(rig.bench.goals) == 1  # never asked for again


def test_a_rejected_run_ends_the_motion(rig):
    rig.motor.start("fr", 1, 0.3)
    rig.bench.answers[0].give(Handle(accepted=False))
    assert "refused" in rig.motor.step()


def test_a_stop_cancels_every_open_run_and_waits_for_it(rig):
    rig.motor.start("fr", 1, 0.3)
    first = rig.bench.accept()
    rig.now = 1.0
    rig.motor.step()
    second = rig.bench.accept()
    rig.motor.stop()
    assert first.cancelled and second.cancelled and rig.now == 1.0


def test_a_run_accepted_after_the_stop_is_cancelled(rig):
    rig.motor.start("fr", 1, 0.3)
    rig.motor.stop()  # gives up waiting: the Bench has not answered
    assert rig.bench.accept().cancelled


def test_without_a_bench_nothing_is_asked_and_the_person_is_told(monkeypatch):
    rig = Rig(monkeypatch, served=False)
    with pytest.raises(RuntimeError, match="bench/run is not served"):
        rig.motor.start("fr", 1, 0.3)
    assert rig.bench.goals == []
