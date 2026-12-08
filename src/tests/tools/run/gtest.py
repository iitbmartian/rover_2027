#!/usr/bin/env python3
"""Run the C++ tests of one layer and judge them from their result files.

usage: gtest.py <unit|ros2> [--packages NAME ...]

colcon test exits 0 when a test fails, so the result files decide. A failed target is run once
more and listed as retried. A target that runs no test fails.
Packages that a narrowed build left out are ignored. With BUS_TESTS_REQUIRED=1 a test
skipped for want of the CAN bus fails. Needs a built workspace.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lint"))
import dep_lint  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
TESTS = REPO / "src" / "tests"
RESULTS = REPO / "build" / "rover_tests" / "test_results" / "rover_tests"
KEPT = REPO / "test-results" / "gtest"  # uploaded with the results of the stage
BUS = re.compile(r"vcan|socketcan|\bCAN\b|No such device", re.IGNORECASE)


def targets(tests, layer):
    """{package: [ctest target, ...]} from the test_*.cpp files of the layer."""
    infix = "ros2_" if layer == "ros2" else ""
    found = {}
    for source in sorted((tests / layer).glob("*/*/test_*.cpp")):
        package = source.parent.name
        found.setdefault(package, []).append(f"{package}_{infix}{source.stem}")
    return found


def read(path):
    """(tests run, failed names, skip messages) of one gtest result file."""
    ran, failed, skipped = 0, [], []
    for case in ET.parse(path).getroot().iter("testcase"):
        skip = case.find("skipped")
        if skip is not None or case.get("result") == "skipped":
            message = "" if skip is None else (skip.get("message") or skip.text or "")
            skipped.append(message.strip())
            continue
        ran += 1
        if case.find("failure") is not None or case.find("error") is not None:
            failed.append(f"{case.get('classname')}.{case.get('name')}")
    return ran, failed, skipped


def judge(results, required):
    errors = []
    for target, result in results.items():
        if result is None or result[0] == 0:
            errors.append(f"{target} ran no test")
            continue
        _, failed, skipped = result
        errors += [f"{target}: {name} failed" for name in failed]
        if required:
            errors += [f"{target}: skipped without the bus: {m}" for m in skipped if BUS.search(m)]
    return errors


def keep(names, results, kept):
    """Copy the result files of these targets, dropping the copy of one that left none."""
    kept.mkdir(parents=True, exist_ok=True)
    for name in names:
        file = f"{name}.gtest.xml"
        (kept / file).unlink(missing_ok=True)
        if (results / file).exists():
            shutil.copy(results / file, kept / file)


def not_built(root):
    """Packages without an install folder: colcon must not look for them."""
    packages = dep_lint.load_packages(root)
    return sorted(n for n in packages if not (root / "install" / n).exists())


def run(names):
    for name in names:
        (RESULTS / f"{name}.gtest.xml").unlink(missing_ok=True)
    command = ["colcon", "test", "--packages-select", "rover_tests"]
    command += ["--packages-ignore", *not_built(REPO)]
    command += ["--event-handlers", "console_direct+"]
    command += ["--ctest-args", "-R", "^(" + "|".join(names) + ")$"]
    subprocess.run(command, cwd=REPO)
    keep(names, RESULTS, KEPT)
    results = {}
    for name in names:
        path = RESULTS / f"{name}.gtest.xml"
        results[name] = read(path) if path.exists() else None
    return results


def run_with_retry(names):
    """({target: result}, [retried test, ...])"""
    results = run(names)
    again = [n for n, r in results.items() if r is None or r[1]]
    if not again:
        return results, []
    retried = [f"{n}: {t}" for n in again for t in (results[n] or (0, ["no result"]))[1]]
    results.update(run(again))
    return results, retried


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layer", choices=["unit", "ros2"])
    ap.add_argument("--packages", nargs="*")
    a = ap.parse_args()
    found = targets(TESTS, a.layer)
    names = [t for p, ts in found.items() if not a.packages or p in a.packages for t in ts]
    if not names:
        print(f"no C++ tests of the {a.layer} layer in these packages")
        return 0
    results, retried = run_with_retry(names)
    errors = judge(results, os.environ.get("BUS_TESTS_REQUIRED") == "1")
    ran = sum(r[0] for r in results.values() if r)
    skipped = sum(len(r[2]) for r in results.values() if r)
    counts = f"{len(names)} targets, {ran} tests run, {skipped} skipped, {len(errors)} problems"
    lines = [f"### C++ {a.layer} tests", "", counts, ""]
    lines += [*[f"- retried: {t}" for t in retried], *[f"- {e}" for e in errors]]
    text = "\n".join(lines)
    print("\n" + text)
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as f:
            f.write(text + "\n\n")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
