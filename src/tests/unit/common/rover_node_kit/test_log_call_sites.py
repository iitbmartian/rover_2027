"""Every line of code in src that logs has one severity, fixed in the code. rclpy keeps one
severity for each line that logs, and raises ValueError when the same line logs another one."""

import ast
from pathlib import Path

import pytest

pytestmark = pytest.mark.unit

SRC = Path(__file__).resolve().parents[4]
LEVELS = {"debug", "info", "warn", "warning", "error", "fatal"}


def moving_severities(source):
    """The line numbers of calls whose logger method comes from getattr or from a conditional."""
    found = []
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        by_name = (
            isinstance(func, ast.Call)
            and isinstance(func.func, ast.Name)
            and func.func.id == "getattr"
            and "log" in ast.unparse(func.args[0]).lower()
        )
        by_condition = (
            isinstance(func, ast.IfExp)
            and isinstance(func.body, ast.Attribute)
            and isinstance(func.orelse, ast.Attribute)
            and {func.body.attr, func.orelse.attr} <= LEVELS
        )
        if by_name or by_condition:
            found.append(node.lineno)
    return found


def test_the_check_finds_a_severity_taken_from_a_name_or_a_condition():
    by_name = "def f(node, level, text):\n    getattr(node.get_logger(), level)(text)\n"
    by_condition = "def f(log, ok, text):\n    (log.info if ok else log.warn)(text)\n"
    assert moving_severities(by_name) == [2]
    assert moving_severities(by_condition) == [2]


def test_the_check_leaves_a_line_with_one_severity_alone():
    fixed = (
        "def f(log, ok, text):\n"
        "    if ok:\n"
        "        log.info(text)\n"
        "    else:\n"
        "        log.warn(text)\n"
    )
    assert moving_severities(fixed) == []


def test_no_source_file_picks_the_severity_of_a_log_line_while_it_runs():
    found = []
    for path in SRC.rglob("*.py"):
        relative = path.relative_to(SRC)
        if "tests" in relative.parts:
            continue
        try:
            lines = moving_severities(path.read_text(encoding="utf-8"))
        except SyntaxError:
            continue  # a template
        found += [f"{relative}:{line}" for line in lines]
    assert found == []
