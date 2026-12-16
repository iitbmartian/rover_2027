"""The stages of one simulator run, in order, with the simulator and the processes faked."""

import json
from types import SimpleNamespace

import pytest
from localisation_testing import sim_compare

pytestmark = pytest.mark.unit


class FakeNode:
    made = []

    def __init__(self, world, keys, gps, sim_time):
        self.world, self.keys, self.with_gps, self.sim_time = world, keys, gps, sim_time
        self.calls, self.usage, self.destroyed = [], {}, False
        self.rows = {k: [] for k in keys}
        self.speeds = {k: [] for k in keys}
        self.truth = [(float(t), 0.5 * t, 0.0, 0.0) for t in range(11)]
        self.truth_speed = [(float(t), 0.5) for t in range(11)]
        self.gps, self.fixes, self.gyro = [], [(1.0, 1.0, 1.0)], [0.1]
        FakeNode.made.append(self)

    def require_quiet(self):
        self.calls.append("quiet")

    def wait_for_controllers(self, sim):
        self.calls.append("controllers")

    def wait_for_unity(self, sim, gps):
        self.calls.append("unity")

    def spin_until(self, condition, what, timeout, alive):
        self.calls.append(what)
        for key in self.keys:
            self.rows[key] = [(float(t), 0.5 * t, 0.0, 0.0) for t in range(11)]
            self.speeds[key] = [(float(t), 0.5) for t in range(11)]
        self.gps = [(t / 5, 0.1 * t, 0.0) for t in range(-10, 51)]  # also while standing still
        assert condition()

    def wait_sim(self, seconds, alive):
        self.calls.append("settle")

    def drive(self, alive):
        self.calls.append("drive")
        return 0.0

    def seconds(self):
        return 10.0

    def destroy_node(self):
        self.destroyed = True


class FakeUsage:
    def __init__(self, pid):
        self.samples = 0

    def sample(self):
        self.samples += 1

    def result(self, wall, sim_seconds):
        return {"cpu_percent": 12.0}


@pytest.fixture
def world(monkeypatch):
    FakeNode.made = []
    state = SimpleNamespace(started=[], stopped=[], environments=[])

    def start(command, log, environment):
        state.started.append(command)
        state.environments.append(environment)
        return SimpleNamespace(pid=len(state.started))

    clock = iter(float(t) for t in range(1000))
    patches = {
        "Comparison": FakeNode,
        "Usage": FakeUsage,
        "start": start,
        "stop": state.stopped.extend,
        "simulator_command": lambda simulator, world, gui, base: ["simulator", simulator, world],
        "chain_command": lambda *a: ["chain"],
        "gps_command": lambda **_: ["gps"],
        "launch_command": lambda algorithm, *a: ["filter", algorithm],
        "time": SimpleNamespace(monotonic=lambda: next(clock)),
    }
    for name, value in patches.items():
        monkeypatch.setattr(sim_compare, name, value)
    monkeypatch.setattr(sim_compare.installed, "require", lambda *_: None)
    monkeypatch.setattr(sim_compare.noise, "write", lambda path: str(path))
    monkeypatch.setattr(sim_compare.noise, "defaults", lambda base: {"gps_horizontal": 0.02})
    monkeypatch.setattr(sim_compare.running, "check", lambda *_: 7)
    monkeypatch.setattr(sim_compare.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(sim_compare.rclpy, "try_shutdown", lambda: None)
    return state


def test_a_gazebo_run_starts_measures_writes_and_stops(world, tmp_path):
    result = sim_compare.run("empty_world", "wheels_imu", tmp_path, algorithms=("ekf",))
    node = FakeNode.made[0]
    assert node.calls == ["quiet", "controllers", "the filters", "settle", "drive"]
    assert world.started == [["simulator", "gazebo", "empty_world"], ["chain"], ["filter", "ekf"]]
    assert world.environments[0]["GZ_PARTITION"].startswith("localisation_")
    assert [p.pid for p in world.stopped] == [3, 2, 1]  # in the reverse order
    assert node.destroyed
    assert (result["world"], result["setup"], result["parameters_checked"]) == (
        "empty_world",
        "wheels_imu",
        7,
    )
    assert result["path_length"] == pytest.approx(5.0)
    assert result["filters"]["ekf"]["cpu_percent"] == 12.0
    assert result["gps"] is None
    saved = json.loads((tmp_path / "empty_world_wheels_imu.json").read_text())
    assert saved["algorithms"] == ["ekf"]


def test_a_setup_with_gps_starts_the_conversion_and_waits_for_it(world, tmp_path):
    result = sim_compare.run("empty_world", "wheels_imu_gps", tmp_path, algorithms=("ekf",))
    assert ["gps"] in world.started
    assert "odometry/gps" in FakeNode.made[0].calls
    assert result["gps"] is not None


def test_unity_waits_for_a_person_and_has_no_gazebo_partition(world, tmp_path):
    sim_compare.run("mars_1", "wheels_imu", tmp_path, algorithms=("ekf",), simulator="unity")
    assert FakeNode.made[0].calls[0] == "unity"
    assert world.environments[0] == {}


def test_what_was_started_is_stopped_when_a_stage_fails(world, tmp_path, monkeypatch):
    def refuse(self, alive):
        raise RuntimeError("the rover never moved")

    monkeypatch.setattr(FakeNode, "drive", refuse)
    with pytest.raises(RuntimeError, match="never moved"):
        sim_compare.run("empty_world", "wheels_imu", tmp_path, algorithms=("ekf",))
    assert len(world.stopped) == 3 and FakeNode.made[0].destroyed
    assert not (tmp_path / "empty_world_wheels_imu.json").exists()


def test_a_filter_without_enough_estimates_is_reported_as_none(monkeypatch):
    node = SimpleNamespace(rows={"ekf": []}, speeds={"ekf": []}, truth=[], truth_speed=[], usage={})
    assert sim_compare.measure(node, 0.0, 1.0, 1.0) == {"ekf": None}
