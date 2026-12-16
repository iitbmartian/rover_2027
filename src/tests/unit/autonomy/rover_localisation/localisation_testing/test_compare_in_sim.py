"""compare_in_sim.py: the command line becomes a selection, and the exit code says how it went."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
from ament_index_python.packages import get_package_prefix

pytestmark = pytest.mark.unit

FILE = Path(
    get_package_prefix("localisation_testing"), "lib/localisation_testing/compare_in_sim.py"
)


@pytest.fixture
def program(monkeypatch):
    spec = importlib.util.spec_from_file_location("compare_in_sim", FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.sessions, module.results, module.interrupted = [], [], False

    class FakeSession:
        def __init__(self, cases, selection, out, domain):
            self.selection, self.out, self.domain = selection, out, domain
            self.results, self.cancelled = module.results, False
            module.sessions.append(self)

        def run(self, tell):
            if module.interrupted:
                raise KeyboardInterrupt
            tell("case", (1, 2, SimpleNamespace(name="empty_world_wheels")))
            tell("line", "STAGE driving 10 %")
            tell("line", "gazebo is up")
            return {"report.pdf": "/out/report.pdf"}

        def cancel(self):
            self.cancelled = True

    monkeypatch.setattr(module, "Session", FakeSession)

    def run(*arguments):
        monkeypatch.setattr("sys.argv", ["compare_in_sim.py", *arguments])
        return module.main()

    module.call = run
    return module


def test_a_clean_session_ends_with_0_and_names_the_report(program, capsys):
    assert program.call() == 0
    out = capsys.readouterr().out
    assert "--- run 1 of 2: empty_world_wheels" in out
    assert "gazebo is up" in out and "STAGE" not in out
    assert "no problems" in out and "report: /out/report.pdf" in out
    assert program.sessions[0].selection.worlds == ("empty_world", "marsyard")


def test_unity_has_its_own_default_world(program):
    program.call("--simulator", "unity")
    assert program.sessions[0].selection.worlds == ("mars_1",)


def test_the_choices_reach_the_selection(program):
    program.call(
        "--world", "bars", "--setup", "wheels_imu", "--repeats", "3", "--gui",
        "--set", "gps_horizontal=0.3", "--out", "/elsewhere", "--domain", "55",
    )  # fmt: skip
    session = program.sessions[0]
    chosen = session.selection
    assert (chosen.worlds, chosen.setups, chosen.repeats, chosen.gui) == (
        ("bars",),
        ("wheels_imu",),
        3,
        True,
    )
    assert [name for name, _ in chosen.noise] == ["gps_horizontal"]
    assert (session.out, session.domain) == ("/elsewhere", 55)


def test_noise_that_cannot_be_read_is_refused(program, capsys):
    with pytest.raises(SystemExit) as ended:
        program.call("--set", "gps_horizontal=loud")
    assert ended.value.code == 2
    assert program.sessions == []


def test_a_run_that_failed_is_a_problem(program, capsys):
    program.results.append({"world": "bars", "setup": "wheels", "error": "died"})
    assert program.call() == 1
    assert "bars / wheels: the run failed" in capsys.readouterr().out


def test_what_is_wrong_with_a_simulator_result_is_listed(program, monkeypatch, capsys):
    monkeypatch.setattr(program, "problems", lambda *_: ["ekf gave no estimates"])
    program.results += [
        {"world": "bars", "setup": "wheels", "kind": "sim"},
        {"world": "quick", "setup": "clean", "kind": "quick"},
    ]
    assert program.call() == 1
    out = capsys.readouterr().out
    assert "bars / wheels: ekf gave no estimates" in out and "quick / clean" not in out


def test_an_interrupted_session_is_cancelled(program):
    program.interrupted = True
    assert program.call() == 130
    assert program.sessions[0].cancelled
