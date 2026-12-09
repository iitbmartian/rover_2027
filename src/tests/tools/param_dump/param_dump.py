#!/usr/bin/env python3
"""Dump the parameters of the drive stack per target, and compare two dumps.

usage:
  param_dump.py static --out DIR [--targets mock,gazebo,unity,real,bench]
  param_dump.py live   --out DIR --target NAME      (needs ROS and the target started)
  param_dump.py compare BEFORE AFTER [--ignore PATTERN ...]

static merges the files the launch composition gives each drive node, on a machine without ROS.
live runs `ros2 param dump` on every running node. Both write `<target>.json` in one shape.
compare lists added, removed and changed values with their origin. --ignore takes fnmatch
patterns for expected renames: a node (`/old_name*`) or `node:parameter` (`*:use_sim_time`).
Exit status: 0 same, 1 a difference, 2 a folder or target that cannot be read.
"""

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from dump_compare import DumpComparer  # noqa: E402
from dump_live import LiveDump  # noqa: E402
from dump_static import TARGETS, StaticDump  # noqa: E402

REPO = HERE.parents[3]


class DumpCommand:
    """The three commands, on arguments already parsed."""

    def __init__(self, args):
        self._args = args

    def run(self):
        return getattr(self, "_" + self._args.command)()

    def _static(self):
        dumper = StaticDump(REPO)
        targets = [t for t in self._args.targets.split(",") if t]
        for target in targets:
            self._write(dumper.dump(target))
        return 0

    def _live(self):
        self._write(LiveDump().dump(self._args.target))
        return 0

    def _compare(self):
        diff = DumpComparer(self._args.ignore).compare(self._args.before, self._args.after)
        for line in diff.lines():
            print(line)
        print(f"{len(diff.differences)} differences")
        return 0 if diff.empty else 1

    def _write(self, result):
        out = Path(self._args.out)
        out.mkdir(parents=True, exist_ok=True)
        path = out / f"{result['target']}.json"
        text = json.dumps(result, indent=2, sort_keys=True, default=str)
        path.write_text(text + "\n", encoding="utf-8")
        values = sum(len(n["parameters"]) for n in result["nodes"].values())
        print(f"{path}: {len(result['nodes'])} nodes, {values} values")


def parser():
    main = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = main.add_subparsers(dest="command", required=True)
    static = commands.add_parser("static")
    static.add_argument("--out", required=True)
    static.add_argument("--targets", default=",".join(TARGETS))
    live = commands.add_parser("live")
    live.add_argument("--out", required=True)
    live.add_argument("--target", required=True)
    compare = commands.add_parser("compare")
    compare.add_argument("before")
    compare.add_argument("after")
    compare.add_argument("--ignore", nargs="*", default=[])
    return main


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        return DumpCommand(args).run()
    except (FileNotFoundError, ValueError, RuntimeError) as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
