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
