import threading

import pytest
import run_layer
from tree import write

pytestmark = pytest.mark.unit

FILE = "import pytest\npytestmark = pytest.mark.ros\n\n\ndef test_a():\n    pass\n"


def fake(results):
    """A pytest that gives the next (exit code, passed, failed names, skipped) of the list."""
    calls = []

    def run(retry):
        calls.append(retry)
        return results[len(calls) - 1]

    return run, calls


def test_a_suite_with_tests_of_the_marker_is_expected_to_run_some(tmp_path):
    suite = write(tmp_path, {"test_a.py": FILE})
    assert run_layer.expects(suite, ["ros", "rostest"])
    assert not run_layer.expects(suite, ["rostest"])


@pytest.mark.parametrize("code,skipped", [(5, 0), (0, 3)])
def test_a_suite_with_tests_that_runs_none_fails(code, skipped):
    assert run_layer.verdict(True, 0, [], skipped, code) == "FAILED: no test ran"


def test_a_suite_without_tests_of_the_layer_is_left_out():
    assert run_layer.verdict(False, 0, [], 0, 5) is None


def test_a_failed_test_is_tried_once_more_and_listed():
    run, calls = fake([(1, 1, ["t::a"], 0), (0, 1, [], 0)])
    result = run_layer.with_retry(run)
    assert calls == [False, True]
    assert result == run_layer.Result(0, 2, [], 0, ["t::a"])


def test_a_test_that_fails_twice_stays_failed():
    run, calls = fake([(1, 0, ["t::a"], 0), (1, 0, ["t::a"], 0)])
    assert run_layer.with_retry(run).failed == ["t::a"]
    assert len(calls) == 2


def test_a_retry_that_runs_nothing_keeps_the_failure():
    run, _ = fake([(1, 0, ["t::a"], 0), (5, 0, [], 0)])
    result = run_layer.with_retry(run)
    assert result.code == 1 and result.failed == ["t::a"]


def test_system_suites_run_when_one_of_their_packages_is_selected():
    def names(layer, packages):
        folder = run_layer.STAGES[layer][0]
        found = run_layer.selected(layer, folder, packages)
        return [n for n, _ in found if n.startswith("system_")]

    assert names("system", ["rover_can_bus"]) == ["system_can_hardware"]
    assert names("system", ["rover_drive_control"]) == ["system_mobility"]
    assert names("ros2", None) == ["system_can_hardware", "system_mobility"]
    assert names("system", ["rover_nav2"]) == []
    assert names("rostest", None) == []


def test_only_a_system_suite_may_skip_as_a_whole_for_the_bus(monkeypatch):
    monkeypatch.delenv("BUS_TESTS_REQUIRED", raising=False)
    failed = "FAILED: no test ran"
    assert run_layer.without_bus("system_can_hardware", failed, 0, 3) == "skipped: no vcan0"
    assert run_layer.without_bus("rover_can_bus", failed, 0, 3) == failed
    monkeypatch.setenv("BUS_TESTS_REQUIRED", "1")
    assert run_layer.without_bus("system_can_hardware", failed, 0, 3) == failed


def test_a_package_inside_the_tests_folder_has_a_suite_under_support():
    suite = run_layer.suites("ros2")["rover_fakes"]
    assert suite == run_layer.TESTS / "ros2" / "support" / "rover_fakes"


def test_a_package_of_the_config_group_has_its_suite_run():
    assert (
        run_layer.suites("unit")["rover_configs"]
        == run_layer.TESTS / "unit" / "config" / "rover_configs"
    )


def test_suites_run_at_once_but_those_on_the_bus_take_turns(tmp_path):
    for name, text in (("a", FILE), ("bus1", "# vcan0"), ("b", FILE), ("bus2", "require_bus()")):
        write(tmp_path, {f"{name}/test_x.py": text})
    chosen = [(name, tmp_path / name) for name in ("a", "bus1", "b", "bus2")]
    together, on_bus, domains = threading.Barrier(3, timeout=10), [], []

    def run(name, suite, domain):
        domains.append(domain)
        if name.startswith("bus"):
            on_bus.append(name)
            assert len(on_bus) == 1  # the other bus suite waits
        if name != "bus2":
            together.wait()  # passes only when a, b and one bus suite run at the same time
        if name.startswith("bus"):
            on_bus.remove(name)
        return name

    assert run_layer.side_by_side(chosen, run, 3) == ["a", "bus1", "b", "bus2"]
    assert len(set(domains)) == 4  # no suite hears another


def test_the_suites_of_the_can_bus_are_known():
    suites = run_layer.suites("ros2")
    assert run_layer.on_the_bus(suites["rover_can_bus"])
    assert run_layer.on_the_bus(suites["rover_can_boards"])
    assert not run_layer.on_the_bus(suites["rover_teleop"])


def test_a_failure_in_a_suite_beside_others_is_raised(tmp_path):
    def run(name, suite, domain):
        raise OSError("no pytest")

    with pytest.raises(OSError):
        run_layer.side_by_side([("a", tmp_path)], run, 2)


def test_coverage_uses_the_tracer_that_leaves_the_loops_their_time(monkeypatch, tmp_path):
    monkeypatch.setattr(run_layer, "COVERAGE", tmp_path)
    monkeypatch.delenv("COVERAGE_CORE", raising=False)
    assert run_layer.coverage_env()["COVERAGE_CORE"] == "sysmon"
