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
    assert workflow["name"] == "ci"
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
