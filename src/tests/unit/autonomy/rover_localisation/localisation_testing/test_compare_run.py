"""The quick comparison: its stages with the processes faked, and what it measures."""

import json
from types import SimpleNamespace

import pytest
from localisation_testing import compare

pytestmark = pytest.mark.unit


def fake_driver(scenario, keys):
    times = [float(t) for t in range(11)]
    return SimpleNamespace(
        begin=0.0,
        seconds=lambda: 10.0,
        rows={k: [(t, 0.5 * t, 0.0, 0.0) for t in times] for k in keys},
        speeds={k: [(t, 0.5) for t in times] for k in keys},
        track=[(t, 0.5 * t, 0.0, 0.0) for t in times],
        track_speed=[(t, 0.5) for t in times],
        usage={},
        done=False,
        started=0.0,
        destroyed=False,
    )


@pytest.fixture
def quick(monkeypatch):
    state = SimpleNamespace(started=[], stopped=[], drivers=[])

    def make(scenario, keys):
        driver = fake_driver(scenario, keys)
        driver.destroy_node = lambda: setattr(driver, "destroyed", True)
        state.drivers.append(driver)
        return driver

    def start(command, log):
        state.started.append(command)
        return SimpleNamespace(pid=len(state.started))

    class Usage:
        def __init__(self, pid):
            pass

        def result(self, wall, sim_seconds):
            return {"cpu_percent": 3.0}

    clock = iter(float(t) for t in range(1000))
    patches = {
        "Driver": make,
        "Usage": Usage,
        "start": start,
        "stop": state.stopped.extend,
        "chain_command": lambda *a: ["chain"],
        "launch_command": lambda algorithm, **_: ["filter", algorithm],
        "time": SimpleNamespace(monotonic=lambda: next(clock), sleep=lambda _: None),
    }
    for name, value in patches.items():
        monkeypatch.setattr(compare, name, value)
    monkeypatch.setattr(compare.installed, "require", lambda *_: None)
    monkeypatch.setattr(compare.noise, "write", lambda path: str(path))
    monkeypatch.setattr(compare.noise, "defaults", lambda base: {})
    monkeypatch.setattr(compare.running, "check", lambda *_: 5)
    monkeypatch.setattr(compare.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(compare.rclpy, "try_shutdown", lambda: None)
    monkeypatch.setattr(compare.rclpy, "ok", lambda: True)

    def spin(driver, timeout_sec):
        driver.done = True

    monkeypatch.setattr(compare.rclpy, "spin_once", spin)
    return state


def test_a_run_drives_measures_writes_and_stops(quick, tmp_path):
    result = compare.run("clean", tmp_path, algorithms=("ekf", "ukf"))
    assert quick.started == [["chain"], ["filter", "ekf"], ["filter", "ukf"]]
    assert [p.pid for p in quick.stopped] == [3, 2, 1]
    assert quick.drivers[0].destroyed
    assert result["parameters_checked"] == 5
    assert result["path_length"] == pytest.approx(5.0)
    assert result["filters"]["ukf"]["cpu_percent"] == 3.0
    assert result["filters"]["ukf"]["rate_hz"] == pytest.approx(1.1)
    assert json.loads((tmp_path / "quick_clean.json").read_text())["kind"] == "quick"


def test_what_was_started_is_stopped_when_the_check_fails(quick, tmp_path, monkeypatch):
    def refuse(*_):
        raise RuntimeError("2 parameters are not as chosen")

    monkeypatch.setattr(compare.running, "check", refuse)
    with pytest.raises(RuntimeError, match="not as chosen"):
        compare.run("clean", tmp_path, algorithms=("ekf",))
    assert len(quick.stopped) == 2 and quick.drivers[0].destroyed


def test_a_filter_without_estimates_is_reported_as_none():
    driver = fake_driver("clean", ["ekf"])
    driver.rows["ekf"] = []
    driver.speeds["ekf"] = []
    driver.usage = {"ekf": SimpleNamespace(result=lambda *_: None)}
    assert compare.measure(driver, "clean", ["ekf"])["filters"] == {"ekf": None}


def test_the_command_line_chooses_scenario_filters_and_wheel_input(monkeypatch, capsys):
    seen = []
    monkeypatch.setattr(compare, "run", lambda *a, **k: seen.append((a, k)) or {})
    monkeypatch.setattr(compare, "table", lambda world, setup, _: f"table of {world} {setup}")
    monkeypatch.setattr(
        "sys.argv",
        [
            "compare",
            "noisy",
            "--algorithm",
            "ekf",
            "--out",
            "/o",
            "--wheel-input",
            "wheel_odometry",
        ],
    )
    compare.main()
    assert seen == [(("noisy", "/o", ["ekf"]), {"wheel_inputs": ("wheel_odometry",)})]
    assert "table of quick noisy" in capsys.readouterr().out
