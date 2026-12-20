"""BoardSamples: what is kept of the board states. SampleRecorder: the CSV and the summary of a run.
EndOfTravel: when a steering has reached its end. RunSettings: the block runs of runs.yaml."""

import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from rover_joints.calibration.samples.board_samples import RECENT, BoardSamples
from rover_joints.calibration.samples.end_of_travel import EndOfTravel
from rover_joints.calibration.samples.sample_recorder import Sample, SampleRecorder
from rover_joints.calibration.session.run_settings import RunSettings

pytestmark = pytest.mark.unit

RUNS_FILE = Path(__file__).resolve().parents[6] / "configs/joints/mobility/calibration/runs.yaml"


def motor(t, encoder=0.0):
    stamp = SimpleNamespace(sec=int(t), nanosec=round((t % 1) * 1e9))
    return SimpleNamespace(
        stamp=stamp,
        encoder=SimpleNamespace(count=encoder),
        magnetic_encoder=SimpleNamespace(count=math.nan),
        imu=SimpleNamespace(gyro_rate=math.nan),
        board_time=math.nan,
        current=math.nan,
        limit1=1,
        limit2=-1,
    )


def state(t, first=0.0, second=0.0):
    return SimpleNamespace(motor1=motor(t, first), motor2=motor(t, second))


def test_the_samples_of_each_motor_are_kept_since_the_mark_and_of_the_run():
    samples = BoardSamples()
    samples.take(state(1.0, 1.0, 10.0))
    samples.mark(1)
    samples.take(state(1.1, 2.0, 20.0))
    run = samples.begin_run(2)
    samples.take(state(1.2, 3.0, 30.0))
    samples.end_run()
    samples.take(state(1.3, 4.0, 40.0))
    assert [s.encoder for s in samples.recent(1)] == [1.0, 2.0, 3.0, 4.0]
    assert [s.encoder for s in samples.marked(1)] == [2.0, 3.0, 4.0] and samples.marked(2) == []
    assert [s.encoder for s in run] == [30.0]


def test_a_repeated_stamp_is_one_sample_and_only_the_newest_are_kept():
    samples = BoardSamples()
    for i in range(RECENT + 5):
        samples.take(state(i))
        samples.take(state(i))
    assert [s.t for s in samples.recent(1)] == list(range(5, RECENT + 5))
    samples.forget_recent(1)
    assert samples.recent(1) == [] and len(samples.recent(2)) == RECENT


def test_a_limit_switch_counts_only_when_the_board_says_it_is_pressed():
    samples = BoardSamples()
    samples.take(state(1.0))
    assert (samples.recent(1)[0].limit1, samples.recent(1)[0].limit2) == (1, 0)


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
    end = EndOfTravel(seconds=1.0, counts=60)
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
    end = EndOfTravel(seconds=1.0, counts=60)
    end.take(0.0, float("nan"))
    end.take(5.0, 10.0)
    assert not end.reached
    end.take(6.0, 10.0)
    assert end.reached


def test_the_file_of_the_rover_gives_the_run_settings():
    found = RunSettings.read(RUNS_FILE)
    assert 0.0 < found.sweep.duty <= 1.0 and found.hold > 0.0
    assert found.sweep.passes >= 2 and found.filter.speeds
    assert found.folder.is_absolute()


@pytest.mark.parametrize(
    "block,changes,word",
    [
        (None, {"hold": 0}, "hold"),
        (None, {"hold": "long"}, "hold"),
        (None, {"retry_seconds": 0}, "retry_seconds"),
        (None, {"record_folder": ""}, "record_folder"),
        (None, {"holdd": 1.0}, "holdd"),
        ("sweep", {"duty": 1.5}, "duty"),
        ("sweep", {"passes": 1}, "passes"),
        ("sweep", {"still_counts": True}, "still_counts"),
        ("sweep", {"pass_secs": 3.0}, "pass_secs"),
        ("signs", {"seconds": math.nan}, "seconds"),
        ("filter", {"speeds": []}, "speeds"),
        ("turn", {"duty": 1.5}, "duty"),
        ("signs", {"duty": 1.5}, "duty"),
        ("turn", {"small_seconds": 0}, "small_seconds"),
        ("turn", {"large_seconds": "long"}, "large_seconds"),
        (None, {"drive": {"turns": 5}}, "drive"),
    ],
)
def test_a_wrong_run_setting_is_refused_with_the_file(tmp_path, block, changes, word):
    tree = yaml.safe_load(RUNS_FILE.read_text(encoding="utf-8"))
    (tree["runs"] if block is None else tree["runs"][block]).update(changes)
    path = tmp_path / "runs.yaml"
    path.write_text(yaml.safe_dump(tree))
    with pytest.raises(ValueError, match=word) as refused:
        RunSettings.read(path)
    assert str(path) in str(refused.value)


def test_the_trace_for_a_plot_is_longer_than_the_recent_samples():
    samples = BoardSamples()
    for i in range(RECENT + 20):
        samples.take(state(i))
    assert len(samples.recent(1)) == RECENT and len(samples.trace(1)) == RECENT + 20
