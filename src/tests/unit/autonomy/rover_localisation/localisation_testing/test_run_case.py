"""One case as a program: what it calls, what it prints and how it ends."""

import signal

import pytest
from localisation_testing import compare, run_case, scenarios, sim_compare

pytestmark = pytest.mark.unit


@pytest.fixture
def calls(monkeypatch):
    seen = []
    monkeypatch.setattr(run_case, "cancel_on_signals", lambda: None)
    monkeypatch.setattr(compare, "run", lambda *a: seen.append(("quick", a)) or {})
    monkeypatch.setattr(sim_compare, "run", lambda *a: seen.append(("sim", a)) or {})
    monkeypatch.setattr(scenarios, "table", lambda world, setup, _: f"table of {world} {setup}")
    return seen


def arguments(kind, world, setup, *more):
    return [
        "--kind", kind, "--world", world, "--setup", setup, "--name", "case1", "--out", "/out",
        "--algorithm", "ekf", "ukf", *more,
    ]  # fmt: skip


def test_a_quick_case_runs_the_quick_comparison(calls, capsys):
    assert run_case.main(arguments("quick", "quick", "clean")) == 0
    assert calls == [
        ("quick", ("clean", "/out", ["ekf", "ukf"], "case1", "", ("individual_wheels",)))
    ]
    assert "table of quick clean" in capsys.readouterr().out


def test_a_simulator_case_gets_every_choice(calls):
    more = ["--gui", "--simulator", "unity", "--base-config", "/base.yaml"]
    more += ["--wheel-input", "individual_wheels", "wheel_odometry"]
    assert run_case.main(arguments("sim", "mars_1", "wheels_imu", *more)) == 0
    both = ("individual_wheels", "wheel_odometry")
    assert calls == [
        (
            "sim",
            (
                "mars_1",
                "wheels_imu",
                "/out",
                ["ekf", "ukf"],
                True,
                "case1",
                "/base.yaml",
                "unity",
                both,
            ),
        )
    ]


def test_a_cancelled_case_ends_with_130(calls, monkeypatch, capsys):
    def interrupted(*_):
        raise KeyboardInterrupt

    monkeypatch.setattr(compare, "run", interrupted)
    assert run_case.main(arguments("quick", "quick", "clean")) == 130
    assert "cancelled" in capsys.readouterr().out


def test_a_failed_case_prints_why_and_ends_with_1(calls, monkeypatch, capsys):
    def broken(*_):
        raise RuntimeError("no /odom")

    monkeypatch.setattr(compare, "run", broken)
    assert run_case.main(arguments("quick", "quick", "clean")) == 1
    assert "no /odom" in capsys.readouterr().err


def test_the_first_signal_cancels_and_later_ones_are_ignored(monkeypatch):
    handlers = {}
    monkeypatch.setattr(signal, "signal", lambda sig, handler: handlers.update({sig: handler}))
    run_case.cancel_on_signals()
    with pytest.raises(KeyboardInterrupt):
        handlers[signal.SIGINT](signal.SIGINT, None)
    assert handlers == {signal.SIGINT: signal.SIG_IGN, signal.SIGTERM: signal.SIG_IGN}
