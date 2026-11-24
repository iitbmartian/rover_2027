#!/usr/bin/env python3
"""Fail if a package lacks the tests that its contents call for.

Every package needs tests. On top of that:
  contract.yaml          a test that calls contract_problems
  launch/*.launch.py     a launch test (generate_test_description)
  config with parameters a test that calls unknown_parameters
  every test_*.py        a layer marker: unit, ros, rostest or sim
  setup.py               tests_require=["pytest"], or colcon finds no tests

A package that cannot follow a rule is listed in .claude/tools/test_check_allow.yaml with a reason.
"""

import re
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
MARKER = re.compile(r"pytest\.mark\.(unit|ros|rostest|sim)\b")


def packages():
    for xml in sorted(SRC.glob("**/package.xml")):
        pkg = xml.parent
        if (pkg / "COLCON_IGNORE").exists() or "third_party" in pkg.parts:
            continue
        yield pkg


def test_files(pkg):
    test_dir = pkg / "test"
    if not test_dir.is_dir():
        return []
    return [
        p for p in test_dir.rglob("*") if p.suffix in (".py", ".cpp") and p.name != "conftest.py"
    ]


def uses(files, needle):
    return any(needle in f.read_text(errors="replace") for f in files)


def problems_for(pkg):
    files = test_files(pkg)
    if not files:
        return ["has no tests"]
    found = []
    setup = pkg / "setup.py"
    if setup.exists() and "tests_require" not in setup.read_text():
        found.append('setup.py has no tests_require=["pytest"], so colcon runs no tests')
    if (pkg / "contract.yaml").exists() and not uses(files, "contract_problems"):
        found.append("has a contract.yaml but no test calls contract_problems")
    launches = list((pkg / "launch").glob("*.launch.py")) if (pkg / "launch").is_dir() else []
    if launches and not uses(files, "generate_test_description"):
        found.append("has launch files but no launch test (generate_test_description)")
    configs = (
        [c for c in (pkg / "config").glob("*.yaml") if "ros__parameters" in c.read_text()]
        if (pkg / "config").is_dir()
        else []
    )
    if configs and not uses(files, "unknown_parameters"):
        found.append("has parameter files but no test calls unknown_parameters")
    for f in files:
        if f.suffix == ".py" and f.name.startswith("test_"):
            if "generate_test_description" in f.read_text() or MARKER.search(f.read_text()):
                continue
            found.append(f"{f.relative_to(pkg)} has no layer marker (unit, ros, rostest or sim)")
    return found


def main():
    allow_file = REPO / ".claude" / "tools" / "test_check_allow.yaml"
    allow = (yaml.safe_load(allow_file.read_text()) if allow_file.exists() else None) or {}
    errors, checked = [], 0
    for pkg in packages():
        name = pkg.name
        if name in allow:
            continue
        checked += 1
        errors += [f"test_check: {name}: {p}" for p in problems_for(pkg)]
    print("\n".join(errors))
    print(f"test_check: checked {checked} packages, {len(errors)} problems")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
