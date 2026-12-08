"""The badges and the coverage table are built from the files a CI run leaves."""

import json
import xml.etree.ElementTree as ET

import pytest
from render_badges import BadgeSet, BadgeStyle, NothingToRender, TestTally
from tree import write

pytestmark = pytest.mark.unit

SVG = "{http://www.w3.org/2000/svg}"
OK, BAD = (
    '<testcase classname="t" name="a"/>',
    '<testcase classname="t" name="b"><failure/></testcase>',
)
SKIP = '<testcase classname="t" name="c" result="skipped"/>'


def junit(*cases):
    return f"<testsuites><testsuite>{''.join(cases)}</testsuite></testsuites>"


def results(root, files):
    return write(root / "stage-results", {k: junit(*v) for k, v in files.items()})


def coverage(root, total, packages=None):
    file = root / "coverage.json"
    file.write_text(json.dumps({"total": total, "packages": packages or {}}))
    return file


def text_of(svg):
    return [node.text for node in ET.fromstring(svg).iter(f"{SVG}text")]


def test_the_results_of_every_stage_are_added_up(tmp_path):
    found = results(
        tmp_path,
        {
            "results-unit/test-results/p-unit.xml": [OK],
            "results-ros2/test-results/p-ros.xml": [OK],
            "firmware-results/test-results/firmware-x-talk.xml": [OK],
        },
    )
    assert TestTally.read(found) == TestTally(passed=3, failed=0, skipped=0)


def test_a_retry_that_passes_replaces_the_failure(tmp_path):
    folder = "results-unit/test-results"
    found = results(
        tmp_path, {f"{folder}/p-unit.xml": [OK, BAD], f"{folder}/p-unit-retry.xml": [OK]}
    )
    assert TestTally.read(found) == TestTally(passed=2, failed=0, skipped=0)


def test_a_retry_that_ran_nothing_leaves_the_failure(tmp_path):
    found = results(tmp_path, {"a/p-unit.xml": [BAD], "a/p-unit-retry.xml": []})
    assert TestTally.read(found) == TestTally(passed=0, failed=1, skipped=0)


def test_cpp_results_count_their_skips(tmp_path):
    found = results(tmp_path, {"results-unit/test-results/gtest/p_test_a.gtest.xml": [OK, SKIP]})
    assert TestTally.read(found) == TestTally(passed=1, failed=0, skipped=1)


def test_no_result_file_is_an_error(tmp_path):
    with pytest.raises(NothingToRender):
        TestTally.read(tmp_path)


def test_no_coverage_file_is_an_error(tmp_path):
    found = results(tmp_path, {"a/p-unit.xml": [OK]})
    with pytest.raises(NothingToRender):
        BadgeSet.read(found, tmp_path / "coverage.json", BadgeStyle.load(), "abc")


def written(tmp_path, cases, total, packages=None):
    found = results(tmp_path, {"a/p-unit.xml": cases})
    badges = BadgeSet.read(found, coverage(tmp_path, total, packages), BadgeStyle.load(), "abc1234")
    badges.write(tmp_path / "out")
    return {p.name: p.read_text(encoding="utf-8") for p in (tmp_path / "out").iterdir()}


def test_the_files_are_two_badges_and_a_table(tmp_path):
    files = written(tmp_path, [OK], 81.26, {"rover_a": 90.0, "rover_b": 12.5})
    assert sorted(files) == ["coverage.md", "coverage.svg", "tests.svg"]
    assert text_of(files["coverage.svg"]) == ["coverage", "81.3%"]
    assert text_of(files["tests.svg"]) == ["tests", "1 passed"]
    assert "| rover_a | 90.0% |\n| rover_b | 12.5% |" in files["coverage.md"]
    assert "abc1234" in files["coverage.md"]


def test_a_failure_is_named_and_red(tmp_path):
    svg = written(tmp_path, [OK, BAD], 50)["tests.svg"]
    assert text_of(svg) == ["tests", "1 passed, 1 failed"]
    assert BadgeStyle.load().failed in svg


@pytest.mark.parametrize(
    "total, name", [(100, "good"), (89.96, "good"), (89.9, "fair"), (60, "low"), (0, "poor")]
)
def test_the_coverage_colour_follows_the_shown_number(total, name):
    style = BadgeStyle.load()
    assert style.coverage_colour(total) == style.colours[name]
