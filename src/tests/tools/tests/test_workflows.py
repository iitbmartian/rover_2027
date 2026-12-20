"""A workflow step must not pass when a command inside it failed."""

import re
from pathlib import Path

import pytest
import yaml

pytestmark = pytest.mark.unit

WORKFLOWS = Path(__file__).resolve().parents[4] / ".github" / "workflows"
PIPE = re.compile(r"(?<!\|)\|(?!\|)")


def test_scheduled_and_manual_runs_are_titled():
    workflow = yaml.safe_load((WORKFLOWS / "ci.yml").read_text(encoding="utf-8"))
    assert workflow["name"] == "CI"
    title = workflow.get("run-name", "")
    assert "github.event_name == 'schedule' && 'Weekly full test of main'" in title
    assert "github.event_name == 'workflow_dispatch' && 'Manual full test'" in title
    # every other event gets an empty name, which GitHub replaces with its default title
    assert title.endswith("|| '' }}")


def test_a_step_with_a_pipe_runs_with_pipefail():
    # only `shell: bash` sets pipefail: the default shell takes the exit code of the last command
    unsafe = []
    for path in sorted(WORKFLOWS.glob("*.yml")):
        for job in yaml.safe_load(path.read_text(encoding="utf-8"))["jobs"].values():
            for step in job["steps"]:
                if PIPE.search(step.get("run", "")) and step.get("shell") != "bash":
                    unsafe.append(f"{path.name}: {step.get('name')}")
    assert unsafe == []


def test_the_coverage_of_main_is_fetched_by_the_tested_script():
    # its arguments and failures are tested in test_baseline_fetch.py
    text = (WORKFLOWS / "ci.yml").read_text(encoding="utf-8")
    assert "baseline_fetch.py" in text
    assert "gh run list" not in text


def test_a_bus_that_cannot_be_created_stops_the_step():
    # `a && b` with a line after it: the step passes when `a` fails
    jobs = yaml.safe_load((WORKFLOWS / "ci.yml").read_text(encoding="utf-8"))["jobs"]
    runs = [step.get("run", "") for job in jobs.values() for step in job["steps"]]
    lines = [line.strip() for run in runs for line in run.splitlines() if "ip link" in line]
    assert lines and [line for line in lines if "&&" in line] == []


def test_no_option_is_glued_to_the_value_before_it():
    # `--limit 10--json` is one word to the shell, and the command that gets it fails
    glued = re.compile(r"[\w\"']--[a-z]")
    found = []
    for path in sorted(WORKFLOWS.glob("*.yml")):
        for job in yaml.safe_load(path.read_text(encoding="utf-8"))["jobs"].values():
            for step in job["steps"]:
                lines = step.get("run", "").splitlines()
                found += [f"{path.name}: {line.strip()}" for line in lines if glued.search(line)]
    assert found == []


def jobs():
    return yaml.safe_load((WORKFLOWS / "ci.yml").read_text(encoding="utf-8"))["jobs"]


def test_badges_are_published_only_by_a_push_to_main_after_the_gate():
    badges = jobs()["badges"]
    assert badges["needs"] == "gate"
    for condition in (
        "!cancelled()",
        "needs.gate.result == 'success'",
        "github.event_name == 'push'",
        "github.ref == 'refs/heads/main'",
    ):
        assert condition in badges["if"]


def test_only_the_badges_job_may_write_to_the_repository():
    workflow = yaml.safe_load((WORKFLOWS / "ci.yml").read_text(encoding="utf-8"))
    assert workflow["permissions"] == {"contents": "read"}
    writers = [
        name
        for name, job in workflow["jobs"].items()
        if "write" in job.get("permissions", {}).values()
    ]
    assert writers == ["badges"]
    assert workflow["jobs"]["badges"]["permissions"] == {"contents": "write"}


def test_the_badge_scripts_and_the_rover_command_exist_where_ci_calls_them():
    text = (WORKFLOWS / "ci.yml").read_text(encoding="utf-8")
    repo = WORKFLOWS.parents[1]
    scripts = re.findall(r"src/tests/tools/run/\w+\.py", text)
    assert {"render_badges.py", "publish_badges.py"} <= {Path(s).name for s in scripts}
    assert [s for s in scripts if not (repo / s).is_file()] == []
    assert "tools/rover setup --ci" in text and "./rover" not in text


@pytest.mark.parametrize("job", ["unit", "ros2"])
def test_a_targeted_build_is_narrowed_to_the_selection(job):
    build = next(s for s in jobs()[job]["steps"] if s.get("name") == "Build packages")
    assert "--packages-up-to $BUILD --packages-ignore $IGNORE" in build["run"]
    env = jobs()[job]["env"]
    assert env["BUILD"] == "${{ needs.scope.outputs.build }}"
    assert env["IGNORE"] == "${{ needs.scope.outputs.ignore }}"
    assert env["ROVER_SUITES"] == "${{ needs.scope.outputs.names }}"
    assert {"build", "ignore"} <= set(jobs()["scope"]["outputs"])


def test_the_rosdep_check_reads_the_source_folder_only():
    text = (WORKFLOWS / "ci.yml").read_text(encoding="utf-8")
    line = re.search(r"rosdep check --from-paths (.*?) --", text)
    assert line[1].split() == ["src"]


def test_a_runner_that_skips_the_radio_bridge_tests_fails():
    jobs = yaml.safe_load((WORKFLOWS / "ci.yml").read_text(encoding="utf-8"))["jobs"]
    checks = [s for s in jobs["ros2"]["steps"] if "no zenoh-bridge-ros2dds" in s.get("run", "")]
    assert len(checks) == 1 and checks[0]["if"] == "always()" and "exit 1" in checks[0]["run"]
    # the step looks for the reason the test gives when it skips itself
    test = WORKFLOWS.parents[1] / "src/tests/ros2/hardware/comms/rover_comms/test_bridge_pair.py"
    assert 'reason="no zenoh-bridge-ros2dds"' in test.read_text(encoding="utf-8")


def test_the_panel_tests_run_in_the_unit_stage_for_the_tools_and_the_configs():
    step = next(s for s in jobs()["unit"]["steps"] if s.get("name") == "Test the terminal panel")
    assert "rover setup --panel" in step["run"] and "src/tests/tools/panel" in step["run"]
    assert "== 'all'" in step["if"] and "'rover_configs'" in step["if"]
    assert "continue-on-error" not in step
