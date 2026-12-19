"""IndependentRun: when one motor may be run alone, and what ends the run. SampleRecorder: the CSV
and the summary of a run."""

import pytest
from rover_drive_control.bench.independent_run import (
    EndOfTravel,
    IndependentRun,
    RunLimits,
    RunState,
)
from rover_drive_control.bench.sample_recorder import Sample, SampleRecorder

pytestmark = pytest.mark.unit


def state(**changes):
    return RunState(**{"braked": False, "driven": False, "ready": True, **changes})


def started(now=10.0, **changes):
    run = IndependentRun(RunLimits())
    request = {"wheel": "fl", "motor": 1, "duty": 0.0, "duration": 0.0, "confirm": True}
    assert run.start(now, state(), **{**request, **changes}) == ""
    return run


def test_the_defaults_are_a_small_duty_for_a_short_time():
    run = started()
    assert (run.wheel, run.motor, run.duty) == ("fl", 1, 0.1)
    assert run.step(11.9, state()) == "" and run.active
    assert run.step(12.0, state()) == "the time is over" and not run.active


@pytest.mark.parametrize(
    "request_changes,state_changes,word",
    [
        ({"confirm": False}, {}, "confirm"),
        ({"wheel": "xx"}, {}, "wheel"),
        ({"motor": 3}, {}, "motor"),
        ({"duty": 0.3}, {}, "duty"),
        ({"duty": float("nan")}, {}, "duty"),
        ({"duration": 11.0}, {}, "duration"),
        ({"duration": -1.0}, {}, "duration"),
        ({}, {"braked": True}, "brake"),
        ({}, {"driven": True}, "driven"),
        ({}, {"ready": False}, "ready"),
    ],
)
def test_a_start_is_refused_with_its_reason(request_changes, state_changes, word):
    run = IndependentRun(RunLimits())
    request = {"wheel": "fl", "motor": 1, "duty": 0.1, "duration": 1.0, "confirm": True}
    why = run.start(0.0, state(**state_changes), **{**request, **request_changes})
    assert word in why and not run.active


def test_a_second_run_is_refused_while_one_is_running():
    run = started()
    why = run.start(10.1, state(), wheel="fr", motor=2, duty=0.1, duration=1.0, confirm=True)
    assert "running" in why and run.wheel == "fl"


@pytest.mark.parametrize(
    "changes,word",
    [
        ({"braked": True}, "brake"),
        ({"ready": False}, "ready"),
        ({"limits": (True, False)}, "limit"),
    ],
)
def test_a_run_ends_by_itself(changes, word):
    run = started()
    assert word in run.step(10.1, state(**changes)) and not run.active


def test_a_switch_that_was_pressed_at_the_start_does_not_end_the_run():
    run = IndependentRun(RunLimits())
    held = state(limits=(True, False))
    run.start(0.0, held, wheel="fl", motor=1, duty=-0.1, duration=1.0, confirm=True)
    assert run.step(0.1, held) == ""
    assert "limit" in run.step(0.2, state(limits=(True, True)))


def test_stop_ends_it():
    run = started()
    run.stop()
    assert not run.active


def test_the_recorder_writes_the_samples_and_a_summary(tmp_path):
    recorder = SampleRecorder(tmp_path, "fl_motor1")
    for i, count in enumerate((65500, 65535, 40, 100)):
        recorder.add(Sample(t=i * 0.01, encoder=count, magnet=10 * i, current=1.0))
    path, summary = recorder.close()
    assert len(path.read_text().splitlines()) == 5
    assert summary["samples"] == 4 and summary["quad_counts"] == 136
    assert summary["magnet_counts"] == 30 and summary["current_mean"] == 1.0
    assert path.with_suffix(".yaml").exists()


@pytest.mark.parametrize("way", [1, -1])
def test_the_end_of_the_travel_is_where_the_motor_stops_turning(way):
    end = EndOfTravel()
    for i in range(300):  # 300 counts/s over the wrap, then still with a count of noise
        end.take(i * 0.01, (65500 + way * 3 * i) % 65536)
        assert not end.reached
    for i in range(300, 390):
        end.take(i * 0.01, (65500 + way * 900 + i % 2) % 65536)
    assert not end.reached
    for i in range(390, 430):
        end.take(i * 0.01, (65500 + way * 900 + i % 2) % 65536)
    assert end.reached


def test_a_motor_that_never_turns_is_at_its_end_after_a_second_and_unknown_counts_say_nothing():
    end = EndOfTravel()
    end.take(0.0, float("nan"))
    end.take(5.0, 10.0)
    assert not end.reached
    end.take(6.0, 10.0)
    assert end.reached
