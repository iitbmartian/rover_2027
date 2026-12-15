#!/usr/bin/env python3
"""Node and message ids of every board project, against configs/can/boards.yaml.

can_ids.py <folder with one folder per project> [path/to/boards.yaml]
"""

import re
import sys
from collections import defaultdict
from pathlib import Path

import yaml

CONFIG = "configs/can/boards.yaml"
DEFINE = re.compile(r"^\s*#define\s+(\w+)\s+(0b[01]+|0x[0-9A-Fa-f]+|\d+)\b", re.MULTILINE)
MAKE = re.compile(r"MAKE_ARBITRATION_ID\(\s*(\w+)\s*,\s*(\w+)\s*\)")
SKIP = {"Drivers", "Middlewares", "build", "Debug", "Release"}


def ids_of(project):
    """{node id: {message types}} used by a project."""
    text = ""
    for path in sorted(project.rglob("*")):
        if path.suffix in {".c", ".h", ".cpp", ".ino"} and not SKIP & set(path.parts):
            code = path.read_text(errors="ignore")
            code = re.sub(r"/\*.*?\*/", "", code, flags=re.DOTALL)
            text += re.sub(r"//.*", "", code) + "\n"
    values = {name: int(number, 0) for name, number in DEFINE.findall(text)}
    used = defaultdict(set)
    for node, kind in MAKE.findall(text):
        if node in values and kind in values:
            used[values[node]].add(values[kind])
    return used


def repo_root():
    """The closest folder above this script that holds .git."""
    for parent in Path(__file__).resolve().parents:
        if (parent / ".git").exists():
            return parent
    sys.exit("no .git above this script: pass the path of boards.yaml")


def main(folder, config):
    nodes = yaml.safe_load(Path(config).read_text())["boards"]
    known = {}  # ids repeat across buses, so one id may name two boards
    for name, node in nodes.items():
        known[node["node_id"]] = "/".join(filter(None, [known.get(node["node_id"]), name]))
    boards = defaultdict(list)
    for project in sorted(p for p in Path(folder).iterdir() if p.is_dir() and p.name[0] != "."):
        for node, kinds in ids_of(project).items():
            boards[node].append(project.name)
            listed = " ".join(f"0x{k:02X}" for k in sorted(kinds))
            name = known.get(node, "not in boards.yaml")
            print(f"{project.name}: node {node} ({name}), types {listed}")
    problems = []
    for node, projects in sorted(boards.items()):
        names = ", ".join(projects)
        if node not in known:
            problems.append(f"node {node} of {names} is not in boards.yaml")
        if len(projects) > 1:
            problems.append(f"node {node} is used by {names}: fine only if they are one board")
    for node, name in sorted(known.items()):
        if node not in boards:
            problems.append(f"{name} (node {node}) has no project here")
    print(f"{len(boards)} node ids, {len(problems)} things to look at")
    for line in problems:
        print("  - " + line)


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2] if len(sys.argv) == 3 else repo_root() / CONFIG)
