import coverage_check
import pytest

pytestmark = pytest.mark.unit

DIFF = """\
diff --git a/src/g/p/a.py b/src/g/p/a.py
--- a/src/g/p/a.py
+++ b/src/g/p/a.py
@@ -1,0 +2,3 @@ def f():
+x
@@ -9 +12 @@
-y
+z
diff --git a/src/g/p/gone.py b/src/g/p/gone.py
--- a/src/g/p/gone.py
+++ /dev/null
@@ -1,2 +0,0 @@
-x
"""


def test_the_changed_lines_of_a_diff():
    assert coverage_check.changed_lines(DIFF) == {"src/g/p/a.py": {2, 3, 4, 12}}


def report(covered, other=10):
    lines = set(range(1, 11))
    return {
        "src/g/p/a.py": (lines, set(range(1, covered + 1))),
        "src/g/q/b.py": (lines, set(range(1, other + 1))),
    }


MAIN = {"packages": {"p": 80.0, "q": 80.0}}


def test_covered_changes_pass():
    errors, notes = coverage_check.evaluate(report(10), {"src/g/p/a.py": {2, 3}}, None, None)
    assert errors == []
    assert any("no result of main" in n for n in notes)


def test_changed_lines_under_ninety_percent_fail():
    errors, _ = coverage_check.evaluate(report(5), {"src/g/p/a.py": {4, 5, 6, 7}}, None, None)
    assert "changed lines: 50.0%" in errors[0]


def test_a_package_below_main_fails_when_it_was_selected():
    errors, _ = coverage_check.evaluate(report(7), {}, MAIN, ["p"])
    assert errors == ["p: 70.0% is below main 80.0%"]


def test_a_package_within_the_tolerance_of_main_passes():
    close = {"packages": {"p": 70.9, "q": 80.0}}  # 70.0 now: 0.9 below, as timing moves it
    assert coverage_check.evaluate(report(7), {}, close, ["p"])[0] == []


def test_a_package_just_beyond_the_tolerance_fails():
    beyond = {"packages": {"p": 71.1, "q": 80.0}}  # 70.0 now: 1.1 below
    assert coverage_check.evaluate(report(7), {}, beyond, ["p"])[0] == [
        "p: 70.0% is below main 71.1%"
    ]


def test_a_package_outside_the_selection_is_left_alone():
    assert coverage_check.evaluate(report(10, other=0), {}, MAIN, ["p"])[0] == []


def test_a_full_run_compares_every_package():
    errors, _ = coverage_check.evaluate(report(7, other=7), {}, MAIN, None)
    assert len(errors) == 2


def test_a_new_package_has_no_number_to_compare_with():
    assert coverage_check.evaluate(report(1), {}, {"packages": {}}, None)[0] == []


def test_the_numbers_per_package():
    assert coverage_check.per_package(report(7)) == {"p": 70.0, "q": 100.0}


def test_lines_that_are_not_statements_are_left_out():
    errors, _ = coverage_check.evaluate(report(1), {"src/g/p/a.py": {50}}, None, None)
    assert errors == []
