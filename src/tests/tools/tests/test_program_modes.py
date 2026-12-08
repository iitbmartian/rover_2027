"""Programs that CMake installs must be executable in git, or ROS cannot find them."""

import re
import subprocess
from pathlib import Path

import pytest

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
EXECUTABLE = "100755"


def git_modes():
    lines = subprocess.run(
        ["git", "ls-files", "-s"], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout.splitlines()
    return {line.split("\t")[1]: line.split()[0] for line in lines}


def installed_programs(cmake):
    """The files named in the install(PROGRAMS ...) blocks of one CMakeLists.txt."""
    text = cmake.read_text()
    variables = {"CMAKE_CURRENT_SOURCE_DIR": str(cmake.parent)}
    for name, value in re.findall(r"^set\((\w+)\s+([^)\s]+)\)", text, re.M):
        variables[name] = expand(value, variables)
    for block in re.findall(r"install\(PROGRAMS(.*?)DESTINATION", text, re.S):
        for item in block.split():
            yield (cmake.parent / expand(item, variables)).resolve()


def expand(value, variables):
    return re.sub(r"\$\{(\w+)\}", lambda m: variables.get(m[1], m[0]), value)


def workflow_programs():
    """Repository files that a workflow runs by their path, without an interpreter in front."""
    command = re.compile(r"^\s*(?:run:\s*)?(?:\./)?(tools/[\w./-]+)(?:\s|$)", re.M)
    for workflow in (REPO / ".github" / "workflows").glob("*.yml"):
        yield from command.findall(workflow.read_text(encoding="utf-8"))


def test_programs_run_by_a_workflow_are_executable_in_git():
    modes = git_modes()
    programs = sorted(set(workflow_programs()))
    assert programs, "no program calls were found, so this test checks nothing"
    assert [p for p in programs if modes.get(p) != EXECUTABLE] == []


def test_tests_reach_the_rover_launcher_in_tools():
    # the launcher is tools/rover: a path ending in / "rover" must go through "tools"
    launcher = re.compile(r"""[)\]\w]\s*/\s*["']rover["']""")
    stale = [
        f"{path.relative_to(REPO).as_posix()}: {line.strip()}"
        for path in (REPO / "src" / "tests").rglob("*.py")
        if path != Path(__file__).resolve()
        for line in path.read_text(encoding="utf-8").splitlines()
        if launcher.search(line)
    ]
    assert stale == []


def test_installed_programs_are_executable_in_git():
    modes = git_modes()
    programs = [
        program.relative_to(REPO).as_posix()
        for cmake in (REPO / "src").rglob("CMakeLists.txt")
        for program in installed_programs(cmake)
        if "${" not in str(program)
    ]
    tracked = [p for p in programs if p in modes]
    assert tracked, "no installed programs were found, so this test checks nothing"
    assert [p for p in tracked if modes[p] != EXECUTABLE] == []
