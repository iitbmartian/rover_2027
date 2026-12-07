#!/usr/bin/env python3
"""Run the tests of firmware boards. Stage 3 of CI, after a build of the packages it names.

usage: board_runner.py <test|packages> [--boards "all" | "name ..."]

test needs the workspace sourced. packages prints what to build first. With no board under
firmware/ it says so, which is not a pass: nothing was tested.
"""

import argparse
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from run_layer import REPO, RESULTS, run_pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "support" / "boards"))
from board_tests.manifest import Catalogue  # noqa: E402

PARTS = ("settings", "frames", "talk", "build")
NONE_YET = "firmware: no boards yet, nothing was tested"


def row_of(passed, failed, skipped):
    if failed or not passed + skipped:
        return "FAILED"
    return "incomplete: skipped tests" if skipped else "ok"


def say(text):
    print(text, flush=True)
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as f:
            f.write(text + "\n")


def chosen(root, boards):
    catalogue = Catalogue.of_repository(root)
    return [catalogue.board(name) for name in catalogue.selected(boards)]


def build_packages(root, boards):
    names = {"rover_can"}
    for board in chosen(root, boards):
        for driver in board.drivers:
            manifest = root / driver / "package.xml"
            if manifest.is_file():
                names.add(ET.parse(manifest).getroot().findtext("name").strip())
    return sorted(names)


def run_part(board, part):
    file = board.suite / f"test_{part}.py"
    result = run_pytest(board.suite, file, "ros", f"firmware-{board.name}-{part}", {**os.environ})
    failed = len(result.failed) or int(result.code != 0)
    return result.passed, failed, result.skipped


def run(root, boards):
    found = chosen(root, boards)
    if not found:
        say(NONE_YET if boards == "all" else "firmware: no board selected")
        return 0
    RESULTS.mkdir(exist_ok=True)
    lines = ["### firmware boards", "", "| board | test | passed | failed | skipped | |"]
    lines.append("|---|---|---|---|---|---|")
    bad = 0
    for board in found:
        for part in PARTS:
            passed, failed, skipped = run_part(board, part)
            row = row_of(passed, failed, skipped)
            bad += row == "FAILED"
            lines.append(f"| {board.name} | {part} | {passed} | {failed} | {skipped} | {row} |")
    say("\n".join(lines))
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["test", "packages"])
    ap.add_argument("--boards", default="all")
    a = ap.parse_args()
    if a.action == "packages":
        print(" ".join(build_packages(REPO, a.boards)))
        return 0
    return run(REPO, a.boards)


if __name__ == "__main__":
    sys.exit(main())
