#!/usr/bin/env python3
"""Merge the coverage of the unit and ros2 layers, then judge it.

usage: coverage_check.py DATA_DIR [DATA_DIR ...] [--base REF] [--main FILE] [--packages NAME ...]

Fails when less than 90% of the changed statements ran (against --base), or when the coverage of a
package is below its number on main (--main, the coverage.json of a run on main). --packages names
the packages a narrowed run selected, only those are compared; without it every package is.
Without the file of main the numbers are reported and pass. Writes test-results/coverage.json.
Python code under src/ is counted, launch files included, whether or not a test imported it.
"""

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
RESULTS = REPO / "test-results"
CHANGED_MINIMUM = 90.0
TOLERANCE = (
    1.0  # percentage points a package may move with timing: ROS 2 tests reach some lines only
)
# on some runs, and rover_gazebo moved 0.6 between two runs of the same code
HUNK = re.compile(r"^@@ -\S+ \+(\d+)(?:,(\d+))? @@")


def counted(path):
    """Whether a path relative to the repository is code the coverage rules look at."""
    parts = Path(path).parts
    return (
        path.endswith(".py")
        and parts[0] == "src"
        and parts[1] not in ("tests", "third_party")
        and parts[-1] != "setup.py"
        and "tools" not in parts  # model generators, run by hand
    )


def changed_lines(diff):
    """{file: {line, ...}} of the lines a `git diff -U0` adds or changes."""
    found, current = {}, None
    for line in diff.splitlines():
        if line.startswith("+++ "):
            current = line[6:] if line.startswith("+++ b/") else None
            continue
        hunk = HUNK.match(line)
        if hunk and current:
            start, count = int(hunk[1]), int(hunk[2] or 1)
            if count:
                found.setdefault(current, set()).update(range(start, start + count))
    return found


def total(report):
    statements = sum(len(s) for s, _ in report.values())
    ran = sum(len(r) for _, r in report.values())
    return 100.0 * ran / statements if statements else 100.0


def judge_changed(report, changed):
    """(errors, notes) about the changed lines."""
    wanted, ran, missed = 0, 0, []
    for name, lines in sorted(changed.items()):
        statements, executed = report.get(name, (set(), set()))
        hit = lines & statements
        wanted += len(hit)
        ran += len(hit & executed)
        if hit - executed:
            missed.append(f"{name}: lines {sorted(hit - executed)}")
    if not wanted:
        return [], ["changed lines: no changed Python statements"]
    share = 100.0 * ran / wanted
    text = f"changed lines: {share:.1f}% of {wanted} statements ran"
    if share < CHANGED_MINIMUM:
        return [f"{text}, {CHANGED_MINIMUM:.0f}% is required. {'; '.join(missed)}"], []
    return [], [text]


def package_of(name):
    """The folder with the package.xml above a file; the third part of the path without one."""
    for folder in Path(name).parents:
        if (REPO / folder / "package.xml").is_file():
            return folder.name
    return name.split("/")[2]


def per_package(report):
    """{package: percent} of a report whose files are src/<path>/<package>/..."""
    packages = {}
    for name, found in report.items():
        packages.setdefault(package_of(name), {})[name] = found
    return {package: round(total(files), 2) for package, files in sorted(packages.items())}


def evaluate(report, changed, main, selected):
    """report is {file: (statements, statements that ran)}, selected the packages to compare
    with main, or None for all. Returns (errors, notes)."""
    errors, notes = judge_changed(report, changed)
    if main is None:
        notes.append("packages: no result of main to compare with")
        return errors, notes
    before = main.get("packages") or {}
    for package, now in per_package(report).items():
        if (selected is None or package in selected) and package in before:
            if now < before[package] - TOLERANCE:
                errors.append(f"{package}: {now:.1f}% is below main {before[package]:.1f}%")
            else:
                notes.append(f"{package}: {now:.1f}% (main {before[package]:.1f}%)")
    return errors, notes


def git(*args):
    return subprocess.run(
        ["git", *args], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout


def measure(data_dirs):
    import coverage

    os.environ.setdefault("ROVER_REPO", str(REPO))
    os.environ.setdefault("ROVER_COVERAGE_DIR", str(RESULTS / "coverage"))
    RESULTS.mkdir(exist_ok=True)
    cov = coverage.Coverage(
        config_file=str(Path(__file__).with_name("coveragerc")),
        data_file=str(RESULTS / "coverage-merged"),
    )
    files = [str(p) for d in data_dirs for p in Path(d).rglob("data.*")]
    if not files:
        sys.exit(f"coverage_check: no coverage data in {data_dirs}")
    cov.combine(files, strict=False, keep=True)
    cov.save()
    report = {}
    for name in filter(counted, git("ls-files", "src").splitlines()):
        if (REPO / name).is_file():
            _, statements, _, missing, _ = cov.analysis2(str(REPO / name))
            report[name] = (set(statements), set(statements) - set(missing))
    return report


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", nargs="+")
    ap.add_argument("--base", help="judge the lines changed since this ref")
    ap.add_argument("--main", type=Path, help="coverage.json of a run on main")
    ap.add_argument("--packages", nargs="*", help="compare only these with main")
    a = ap.parse_args()
    report = measure(a.data)
    changed = {}
    if a.base:
        diff = git("diff", "-U0", f"{a.base}...HEAD", "--", "src")
        changed = {k: v for k, v in changed_lines(diff).items() if counted(k)}
    before = json.loads(a.main.read_text()) if a.main and a.main.is_file() else None
    errors, notes = evaluate(report, changed, before, a.packages or None)
    numbers = {"total": total(report), "packages": per_package(report)}
    (RESULTS / "coverage.json").write_text(json.dumps(numbers))
    lines = [f"total: {total(report):.1f}%", *notes, *errors]
    text = "\n".join(["### coverage (unit and ros2)", "", *[f"- {n}" for n in lines]])
    print(text)
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as f:
            f.write(text + "\n\n")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
