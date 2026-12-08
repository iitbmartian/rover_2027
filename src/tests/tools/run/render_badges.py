#!/usr/bin/env python3
"""Render the README badges and the coverage table from the files of a CI run.

usage: render_badges.py RESULTS_DIR COVERAGE_JSON OUT_DIR

RESULTS_DIR holds the downloaded result artifacts: the junit files of run_layer.py and
board_runner.py, and the gtest/ files of gtest.py. COVERAGE_JSON is written by coverage_check.py.
Writes tests.svg, coverage.svg and coverage.md. Exit 1 when an input is missing.
"""

import json
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from xml.sax.saxutils import escape

import gtest
import yaml
from run_layer import read_junit

SETTINGS = Path(__file__).with_name("badges.yaml")
CHARACTER = 7  # pixels per character of 11 px Verdana, rounded up
PADDING = 6
SVG = """\
<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="20" role="img">
  <title>{label}: {value}</title>
  <rect width="{left}" height="20" fill="{label_colour}"/>
  <rect x="{left}" width="{right}" height="20" fill="{colour}"/>
  <g fill="#fff" text-anchor="middle" font-family="Verdana,DejaVu Sans,sans-serif" font-size="11">
    <text x="{label_x}" y="14" textLength="{label_length}">{label}</text>
    <text x="{value_x}" y="14" textLength="{value_length}">{value}</text>
  </g>
</svg>
"""


class NothingToRender(RuntimeError):
    pass


@dataclass(frozen=True)
class BadgeStyle:
    colours: dict
    steps: tuple  # (least percent, colour name), highest first

    @classmethod
    def load(cls, path=SETTINGS):
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        return cls(data["colours"], tuple(map(tuple, data["coverage"])))

    @property
    def passed(self):
        return self.colours["good"]

    @property
    def failed(self):
        return self.colours["poor"]

    def coverage_colour(self, percent):
        shown = round(percent, 1)
        return next(self.colours[name] for least, name in self.steps if shown >= least)


@dataclass(frozen=True)
class Badge:
    label: str
    value: str
    colour: str

    def svg(self, label_colour):
        label_length, value_length = (len(t) * CHARACTER for t in (self.label, self.value))
        left, right = label_length + 2 * PADDING, value_length + 2 * PADDING
        return SVG.format(
            width=left + right,
            left=left,
            right=right,
            label=escape(self.label),
            value=escape(self.value),
            label_colour=label_colour,
            colour=self.colour,
            label_x=left / 2,
            value_x=left + right / 2,
            label_length=label_length,
            value_length=value_length,
        )


@dataclass(frozen=True)
class TestTally:
    __test__ = False  # not a test class, whatever pytest thinks of the name

    passed: int
    failed: int
    skipped: int

    @classmethod
    def read(cls, folder):
        files = sorted(Path(folder).rglob("*.xml"))
        counts = [cls._of(f) for f in files if not f.stem.endswith("-retry")]
        if not counts:
            raise NothingToRender(f"no test result file in {folder}")
        return cls(*map(sum, zip(*counts, strict=True)))

    @staticmethod
    def _of(file):
        """(passed, failed, skipped) of one result file and its retry."""
        if file.name.endswith(".gtest.xml"):
            ran, failed, skipped = gtest.read(file)
            return ran - len(failed), len(failed), len(skipped)
        passed, failed, skipped = read_junit(file)
        more, still, again_skipped = read_junit(file.with_name(f"{file.stem}-retry.xml"))
        if more or still or again_skipped:  # an empty retry leaves the first outcome
            passed, failed = passed + more, still
        return passed, len(failed), skipped

    @property
    def text(self):
        failed = f", {self.failed} failed" if self.failed else ""
        return f"{self.passed} passed{failed}"


@dataclass(frozen=True)
class BadgeSet:
    tally: TestTally
    total: float
    packages: dict
    style: BadgeStyle
    commit: str

    @classmethod
    def read(cls, results, coverage, style, commit):
        if not Path(coverage).is_file():
            raise NothingToRender(f"no coverage file {coverage}")
        numbers = json.loads(Path(coverage).read_text(encoding="utf-8"))
        tally = TestTally.read(results)
        return cls(tally, numbers["total"], numbers["packages"], style, commit)

    def files(self):
        """{file name: text} of everything that is published."""
        colour = self.style.failed if self.tally.failed else self.style.passed
        tests = Badge("tests", self.tally.text, colour)
        covered = Badge("coverage", f"{self.total:.1f}%", self.style.coverage_colour(self.total))
        label = self.style.colours["label"]
        return {
            "tests.svg": tests.svg(label),
            "coverage.svg": covered.svg(label),
            "coverage.md": self._table(),
        }

    def write(self, folder):
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        for name, text in self.files().items():
            (folder / name).write_text(text, encoding="utf-8", newline="\n")

    def _table(self):
        lines = [
            "# Coverage of main",
            "",
            f"Commit {self.commit}. Python statements that ran in the unit and ros2 layers.",
            f"Tests: {self.tally.text}, {self.tally.skipped} skipped.",
            "",
            "| package | coverage |",
            "|---|---|",
            *[f"| {name} | {value:.1f}% |" for name, value in sorted(self.packages.items())],
            f"| **total** | **{self.total:.1f}%** |",
        ]
        return "\n".join(lines) + "\n"


def main():
    results, coverage, out = sys.argv[1:]
    commit = os.environ.get("GITHUB_SHA", "unknown")[:7]
    try:
        badges = BadgeSet.read(results, coverage, BadgeStyle.load(), commit)
    except NothingToRender as error:
        print(f"::error::badges: {error}")
        return 1
    badges.write(out)
    print(f"badges: {badges.tally.text}, coverage {badges.total:.1f}%, written to {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
