#!/usr/bin/env python3
"""Fail unless every stage that had to run passed. The last job of the workflow, `gate`.

usage: gate.py <packages> <boards> <chips> <projects> stage=result ...

`scope` and `lint` always have to succeed. `unit` and `ros2` may be skipped when the selection
is empty, and in no other case. `firmware` may be skipped when no board and no imported project
is selected (no chips).
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "support" / "boards"))
from board_tests.manifest import Catalogue

REPO = Path(__file__).resolve().parents[4]
OPTIONAL = ("unit", "ros2")


def coverage_of_boards(boards, exist):
    if not exist:
        return "firmware: no boards yet, nothing was tested"
    return f"firmware boards: {boards or 'no board selected'}"


def coverage_of_projects(projects):
    return f"firmware imported projects: {projects or 'none selected'}"


def problems(results, packages, chips):
    found = []
    for stage, result in results.items():
        wanted = chips if stage == "firmware" else packages
        optional = stage in OPTIONAL or stage == "firmware"
        skipped_by_selection = optional and result == "skipped" and wanted == ""
        if result != "success" and not skipped_by_selection:
            found.append(f"{stage}: {result}")
    return found


def main():
    packages, boards, chips, projects, *stages = sys.argv[1:]
    results = dict(stage.split("=", 1) for stage in stages)
    found = problems(results, packages, chips)
    print(f"stages: {results}, selected: {packages or 'nothing'}")
    print(coverage_of_boards(boards, Catalogue.of_repository(REPO).names()))
    print(coverage_of_projects(projects))
    for problem in found:
        print(f"gate: {problem}")
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
