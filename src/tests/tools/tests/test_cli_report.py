"""The Markdown report of `rover test sim --report`."""

import pytest
from rover_cli.commands.quality.report import JunitResults, SimReport, TreeState
from tree import write

pytestmark = pytest.mark.unit

FIRST = """<testsuites><testsuite>
<testcase classname="test_sim" name="drives"/>
<testcase classname="test_sim" name="turns"><failure message="no"/></testcase>
<testcase classname="test_sim" name="camera"><skipped message="no display"/></testcase>
</testsuite></testsuites>"""
RETRY = """<testsuites><testsuite>
<testcase classname="test_sim" name="turns"/>
</testsuite></testsuites>"""


@pytest.fixture
def cases(tmp_path):
    write(tmp_path, {"rover_bringup-sim.xml": FIRST, "rover_bringup-sim-retry.xml": RETRY})
    return JunitResults(tmp_path, "sim").cases()


def test_a_retry_decides_the_outcome(cases):
    outcomes = {c.name: (c.outcome, c.retried) for c in cases}
    assert outcomes["test_sim::turns"] == ("passed", True)
    assert outcomes["test_sim::drives"] == ("passed", False)


def test_the_report_says_what_ran_what_did_not_and_on_which_tree(cases):
    tree = TreeState("abc123", "reorg", (" M rover",))
    report = SimReport("rover test sim", 0, cases, tree, (("hardware", "a person runs it"),))
    text = report.text("2026-12-07 10:00")
    assert "## Simulator tests: passed" in text
    assert "Commit: abc123 (reorg)" in text
    assert "1 uncommitted" in text and " M rover" in text
    assert "| rover_bringup | 2 | 0 | 1 |" in text
    assert "`rover test sim`" in text
    assert "no display" in text
    assert "hardware: a person runs it" in text
    assert "test_sim::turns" in text


def test_a_run_without_results_never_reads_as_passed():
    report = SimReport("rover test sim", 1, (), TreeState("abc", "x", ()), ())
    text = report.text("now")
    assert "FAILED" in text and "no test result" in text and "clean" in text
    empty = SimReport("rover test sim", 0, (), TreeState("abc", "x", ()), ()).text("now")
    assert "Simulator tests: no test ran" in empty
