import os
import subprocess
import sys
from pathlib import Path

import gate
import pytest

pytestmark = pytest.mark.unit


def judge(
    scope="success",
    lint="success",
    unit="success",
    ros2="success",
    firmware="success",
    packages="all",
    chips="stm32",
):
    stages = {"scope": scope, "lint": lint, "unit": unit, "ros2": ros2, "firmware": firmware}
    return gate.problems(stages, packages, chips)


def test_every_stage_passed():
    assert judge() == []


def test_stages_may_be_skipped_when_nothing_was_selected():
    skipped = {"unit": "skipped", "ros2": "skipped", "firmware": "skipped"}
    assert judge(**skipped, packages="", chips="") == []


@pytest.mark.parametrize(
    "case",
    [
        {"unit": "failure"},
        {"ros2": "cancelled"},
        {"unit": "skipped"},
        {"lint": "failure", "unit": "skipped", "ros2": "skipped", "packages": ""},
        {
            "scope": "failure",
            "lint": "skipped",
            "unit": "skipped",
            "ros2": "skipped",
            "packages": "",
        },
        {"lint": "skipped", "packages": ""},
        {"firmware": "skipped"},
        {"firmware": "failure", "chips": ""},
    ],
)
def test_anything_else_fails(case):
    assert judge(**case)


@pytest.mark.parametrize(
    "boards,exist,expected",
    [("all", [], "no boards yet"), ("", ["lamp"], "no board selected"), ("lamp", ["lamp"], "lamp")],
)
def test_what_the_firmware_stage_covered_is_said(boards, exist, expected):
    assert expected in gate.coverage_of_boards(boards, exist)


def test_firmware_skipped_while_an_imported_project_chip_is_selected_fails():
    assert judge(firmware="skipped", packages="", unit="skipped", ros2="skipped", chips="stm32")


@pytest.mark.parametrize(
    "projects,expected",
    [("", "none selected"), ("all", "all"), ("stm32/A esp32/B", "stm32/A esp32/B")],
)
def test_what_the_firmware_projects_covered_is_said(projects, expected):
    assert expected in gate.coverage_of_projects(projects)


def test_the_gate_runs_on_a_python_without_yaml(tmp_path):
    # the gate job runs on setup-python with no packages installed
    (tmp_path / "yaml.py").write_text("raise ImportError('no yaml here')\n")
    script = Path(gate.__file__)
    args = [sys.executable, str(script), "", "", "", "", "scope=success", "lint=success"]
    args += ["unit=skipped", "ros2=skipped", "firmware=skipped"]
    env = {"PYTHONPATH": str(tmp_path), "SYSTEMROOT": os.environ.get("SYSTEMROOT", "")}
    done = subprocess.run(args, capture_output=True, text=True, env=env)
    assert done.returncode == 0, done.stderr
