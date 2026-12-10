"""The offline drive harness: small runs of the guard and tuner batches pass, and a guard that is
too slow to see an overload is reported as missed."""

import sys
from pathlib import Path

import pytest

HARNESS = Path(__file__).resolve().parents[1] / "drive_harness"
sys.path.insert(0, str(HARNESS))

import guard_batch  # noqa: E402
import tuner_batch  # noqa: E402
from wheel_plant import Chain, Motor, WheelPlant  # noqa: E402

pytestmark = pytest.mark.unit


def test_a_small_guard_batch_has_no_false_alarm_and_finds_the_overloads(capsys):
    assert guard_batch.main(["--n", "20", "--tp", "6", "--jobs", "2"]) == 0
    assert "false alarms 0" in capsys.readouterr().out


def test_a_small_tuner_batch_accepts_nothing_unsafe(capsys):
    assert tuner_batch.main(["--n", "4", "--jobs", "2"]) == 0
    assert "0 unsafe or unstable accepts" in capsys.readouterr().out


def test_the_report_fails_on_a_false_alarm():
    normal = {
        "normal": True,
        "extra": "none",
        "kind": "climb",
        "slope": 0.0,
        "v": 1.0,
        "hold": 1,
        "delay": 0,
    }
    out = [(normal, {"alarm_t": 3.0, "heat_max": 0.1})]
    assert guard_batch.report(out) is False


def test_the_plant_sticks_below_its_friction_and_the_motor_follows_the_file():
    plant = WheelPlant(Motor.of("drive"), 1.0, 0.5, 2.0)
    for _ in range(100):
        plant.step(0.01, 0.001)  # far below what static friction holds
    assert plant.vel == 0.0
    for _ in range(2000):
        plant.step(1.0, 0.001)
    assert plant.vel == pytest.approx(5.3, rel=0.1)  # the 5.3 rad/s no load speed of the wheel


def test_the_chain_delays_the_duty_and_holds_the_measurement():
    chain = Chain(delay=2, hold=3, noise=0.0, seed=1)
    assert [chain.send(u) for u in (1.0, 2.0, 3.0)] == [0.0, 0.0, 1.0]
    assert [chain.measure(v) for v in (1.0, 2.0, 3.0, 4.0)] == [1.0, 1.0, 1.0, 4.0]
