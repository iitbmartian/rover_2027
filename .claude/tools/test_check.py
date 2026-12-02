#!/usr/bin/env python3
"""Fail if a package lacks the tests that its contents call for.

The tests mirror src: those of src/<group>/<name> live in src/tests/<group>/<name>. Every package
needs a suite there, listed as a test_depend in rover_tests/package.xml. On top of that:
  contract.yaml          a test that calls contract_problems
  launch/*.launch.py     a launch test (generate_test_description), or a sim test
  config with parameters a test that calls unknown_parameters
  every test_*.py        a layer marker: unit, ros, rostest or sim
  a suite CMakeLists.txt a COLCON_IGNORE next to it, or colcon sees a second package
A suite folder without a package is an error. The helpers in src/tests/rover_test_utils keep their
own tests next to them. A package that cannot follow a rule is listed in
.claude/tools/test_check_allow.yaml with a reason.
"""

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
TESTS = SRC / "tests"
GROUPS = ("interfaces", "autonomy", "simulation", "hardware", "controls", "bringup")
HELPERS = "rover_test_utils"
CONTAINER = "rover_tests"
MARKER = re.compile(r"pytest\.mark\.(unit|ros|rostest|sim)\b")


def packages():
    found = {}
    for xml in sorted(SRC.glob("**/package.xml")):
        pkg = xml.parent
        if (pkg / "COLCON_IGNORE").exists() or "third_party" in pkg.parts:
            continue
        found[ET.parse(xml).getroot().findtext("name").strip()] = pkg
    return found


def test_files(folder):
    if not folder.is_dir():
        return []
    return [
        p
        for p in folder.rglob("*")
        if p.suffix in (".py", ".cpp") and p.name != "conftest.py" and "__pycache__" not in p.parts
    ]


def uses(files, needle):
    return any(needle in f.read_text(errors="replace") for f in files)


def marker_problems(files, base):
    found = []
    for f in files:
        if f.suffix == ".py" and f.name.startswith("test_"):
            text = f.read_text()
            if "generate_test_description" not in text and not MARKER.search(text):
                found.append(
                    f"{f.relative_to(base)} has no layer marker (unit, ros, rostest or sim)"
                )
    return found


def content_problems(pkg, files):
    found = []
    if (pkg / "contract.yaml").exists() and not uses(files, "contract_problems"):
        found.append("has a contract.yaml but no test calls contract_problems")
    launched = uses(files, "generate_test_description") or uses(files, "pytest.mark.sim")
    if list(pkg.glob("launch/*.launch.py")) and not launched:
        found.append(
            "has launch files but no launch test (generate_test_description or a sim test)"
        )
    configs = [c for c in pkg.glob("config/*.yaml") if "ros__parameters" in c.read_text()]
    if configs and not uses(files, "unknown_parameters"):
        found.append("has parameter files but no test calls unknown_parameters")
    return found


def suite_problems(name, pkg, listed):
    suite = TESTS / pkg.relative_to(SRC)
    files = test_files(suite)
    if not files and not (suite / "CMakeLists.txt").exists():
        return [f"has no tests, expected them in {suite.relative_to(REPO)}"]
    found = content_problems(pkg, files) + marker_problems(files, suite)
    if name not in listed:
        found.append(f"is missing as a test_depend in {CONTAINER}/package.xml")
    return found


def helper_problems(pkg):
    files = test_files(pkg / "test")
    if not files:
        return ["has no tests"]
    found = marker_problems(files, pkg)
    setup = pkg / "setup.py"
    if setup.exists() and "tests_require" not in setup.read_text():
        found.append('setup.py has no tests_require=["pytest"], so colcon runs no tests')
    return found


def colcon_ignore_problems():
    """A suite with a CMakeLists.txt needs a COLCON_IGNORE, or colcon sees a second package."""
    return [
        f"test_check: {cmake.parent.relative_to(REPO)} has a CMakeLists.txt and no COLCON_IGNORE"
        for cmake in sorted(TESTS.glob("*/*/CMakeLists.txt"))
        if not (cmake.parent / "COLCON_IGNORE").exists()
    ]


def main():
    allow_file = REPO / ".claude" / "tools" / "test_check_allow.yaml"
    allow = (yaml.safe_load(allow_file.read_text()) if allow_file.exists() else None) or {}
    pkgs = packages()
    root = ET.parse(pkgs[CONTAINER] / "package.xml").getroot()
    listed = {d.text.strip() for d in root.findall("test_depend")}
    errors, checked = [], 0
    for name, pkg in pkgs.items():
        if name in allow or name == CONTAINER:
            continue
        checked += 1
        found = helper_problems(pkg) if name == HELPERS else suite_problems(name, pkg, listed)
        errors += [f"test_check: {name}: {p}" for p in found]
    errors += colcon_ignore_problems()
    mirrored = {p.relative_to(SRC) for p in pkgs.values()}
    for group in GROUPS:
        for suite in sorted((TESTS / group).glob("*")):
            if suite.is_dir() and suite.relative_to(TESTS) not in mirrored:
                where = suite.relative_to(TESTS)
                errors.append(f"test_check: src/tests/{where} has no package src/{where}")
    print("\n".join(errors))
    print(f"test_check: checked {checked} packages, {len(errors)} problems")
    if errors:
        print(
            "fix: add what is named above in src/tests/<group>/<package>/. "
            "See src/tests/rover_tests/README.md"
        )
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
