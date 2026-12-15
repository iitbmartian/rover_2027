#!/usr/bin/env python3
"""Check the contract.yaml files that sit next to packages in src/.

A contract lists the topics, services and actions a package uses. Each file needs a package name
equal to its folder, a status, and relative topic names with a type. A `*` in a name stands for one
segment (`can/*/tx`) and sits only as a whole segment or at the start or end of one.
"""

import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
sys.path.append(str(REPO / "src" / "tests" / "support" / "rover_test_utils" / "rover_test_utils"))
from name_pattern import NamePattern  # noqa: E402

STATUSES = {"planned", "active", "deprecated"}
SIDES = ("subscribes", "publishes", "bridged_from_gazebo")
NAMED_SIDES = ("services", "actions")  # entries have a name and a type instead of a topic


# folders under src that hold no contract, config or launch file of the team's packages
NOT_OURS = {"tests", "third_party", "gz_ros2_control", "project"}


def source_files(root, pattern):
    """Files of the pattern in src, in folders at any depth."""
    src = root / "src"
    found = src.rglob(pattern)
    return sorted(p for p in found if not NOT_OURS & set(p.relative_to(src).parts))


def star_errors(where, name):
    problem = NamePattern(str(name)).problem()
    return [f"{where}: {name}: {problem}"] if problem else []


def check(path):
    data = yaml.safe_load(path.read_text()) or {}
    where = path.relative_to(REPO)
    errors = []
    if data.get("package") != path.parent.name:
        errors.append(f"{where}: package must be {path.parent.name}")
    if data.get("status") not in STATUSES:
        errors.append(f"{where}: status must be one of {sorted(STATUSES)}")
    if data.get("status") == "active" and not (path.parent / "package.xml").exists():
        errors.append(f"{where}: status is active but the folder has no package.xml")
    for side in SIDES:
        for item in data.get(side) or []:
            if "topic" not in item or "type" not in item:
                errors.append(f"{where}: {side} entries need topic and type")
            elif str(item["topic"]).startswith("/"):
                errors.append(f"{where}: use a relative topic name, got {item['topic']}")
            else:
                errors += star_errors(where, item["topic"])
    for side in NAMED_SIDES:
        for item in data.get(side) or []:
            if "name" not in item or "type" not in item:
                errors.append(f"{where}: {side} entries need name and type")
            elif str(item["name"]).startswith("/"):
                errors.append(f"{where}: use a relative {side[:-1]} name, got {item['name']}")
            else:
                errors += star_errors(where, item["name"])
    return errors


def main():
    files = source_files(REPO, "contract.yaml")
    errors = [e for f in files for e in check(f)]
    for e in errors:
        print("contract_check:", e)
    print(f"contract_check: {len(files)} files, {len(errors)} errors")
    if errors:
        print(
            "fix: edit the contract.yaml named above. Topics are relative names. "
            "See docs/structure/nodes.md"
        )
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
