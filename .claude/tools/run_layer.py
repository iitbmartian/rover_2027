#!/usr/bin/env python3
"""Run one test layer over the packages, with junit files and a summary table.

usage: run_layer.py <unit|ros|rostest|sim> [--packages NAME ...] [--cov]

Runs `pytest -m <layer>` in the test suite of each package, which mirrors it:
src/tests/<group>/<package> (see suites.py). The sim layer of localisation_testing is in its own
sim folder. A package with no test in the layer is skipped. Needs the
workspace sourced. Results go to test-results/ and, in CI, to the job summary.
"""

import argparse
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from suites import LOCALISATION_SIM, LOCALISATION_TESTING, suite_of

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
RESULTS = REPO / "test-results"
NO_TESTS = 5  # pytest exit code when nothing matched the marker


def package_dirs():
    return {
        ET.parse(xml).getroot().findtext("name").strip(): xml.parent
        for xml in sorted(SRC.glob("**/package.xml"))
        if not (xml.parent / "COLCON_IGNORE").exists()
    }


def suites(layer):
    """Name of the tested package -> the folder with its tests, which mirrors its place in src."""
    tests = SRC / "tests"
    found = {}
    for name, pkg in package_dirs().items():
        folder = suite_of(pkg)
        if folder.is_dir() and tests not in pkg.parents:
            found[name] = folder
    own = tests / "rover_test_utils" / "test"
    if own.is_dir():
        found["rover_test_utils"] = own
    if layer == "sim" and LOCALISATION_SIM.is_dir():
        found[LOCALISATION_TESTING] = LOCALISATION_SIM
    return found


def python_modules(pkg):
    return [p.name for p in pkg.iterdir() if (p / "__init__.py").exists() and p.name != "test"]


def counts(junit):
    if not junit.exists():
        return 0, 0, 0
    suite = ET.parse(junit).getroot()
    suite = suite if suite.tag == "testsuite" else suite[0]
    tests, bad, skipped = (int(suite.get(k, 0)) for k in ("tests", "failures", "skipped"))
    bad += int(suite.get("errors", 0))
    return tests - bad - skipped, bad, skipped


def run(name, suite, source, layer, cov):
    junit = RESULTS / f"{name}-{layer}.xml"
    cmd = [sys.executable, "-m", "pytest", ".", "-m", layer, "-q", "-p", "no:cacheprovider"]
    cmd += [f"--junitxml={junit}"]
    if cov:
        mods = python_modules(source)
        cmd += [f"--cov={m}" for m in mods] + ["--cov-report=term"]
        cmd += [f"--cov-report=xml:{RESULTS / f'{name}-{layer}-coverage.xml'}"] if mods else []
    print(f"\n=== {name} ({layer})", flush=True)
    env = {**os.environ, "ROVER_SIM": "1"} if layer == "sim" else None
    return subprocess.run(cmd, cwd=suite, env=env).returncode, junit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layer", choices=["unit", "ros", "rostest", "sim"])
    ap.add_argument("--packages", nargs="*", help="only these packages")
    ap.add_argument("--cov", action="store_true", help="report coverage of the package code")
    a = ap.parse_args()
    RESULTS.mkdir(exist_ok=True)
    rows, failed = [], False
    sources = package_dirs()
    for name, suite in suites(a.layer).items():
        if a.packages is not None and name not in a.packages:
            continue
        code, junit = run(name, suite, sources[name], a.layer, a.cov)
        if code == NO_TESTS:
            junit.unlink(missing_ok=True)
            continue
        passed, bad, skipped = counts(junit)
        failed |= code != 0
        rows.append((name, passed, bad, skipped, "ok" if code == 0 else "FAILED"))
    lines = [
        f"### {a.layer} tests",
        "",
        "| package | passed | failed | skipped | |",
        "|---|---|---|---|---|",
    ]
    lines += [f"| {n} | {p} | {b} | {s} | {r} |" for n, p, b, s, r in rows]
    table = "\n".join(lines)
    print("\n" + table)
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a") as f:
            f.write(table + "\n\n")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
