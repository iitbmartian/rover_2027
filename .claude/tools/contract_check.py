#!/usr/bin/env python3
"""Check the contract.yaml files that sit next to packages in src/.

A contract lists the topics, services and actions a package uses. Each file needs a package name
equal to its folder, a status, and relative topic names with a type.
"""

import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
STATUSES = {"planned", "active", "deprecated"}
SIDES = ("subscribes", "publishes", "bridged_from_gazebo")
NAMED_SIDES = ("services", "actions")  # entries have a name and a type instead of a topic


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
    for side in NAMED_SIDES:
        for item in data.get(side) or []:
            if "name" not in item or "type" not in item:
                errors.append(f"{where}: {side} entries need name and type")
            elif str(item["name"]).startswith("/"):
                errors.append(f"{where}: use a relative {side[:-1]} name, got {item['name']}")
    return errors


def main():
    src = REPO / "src"
    nested = src.glob("autonomy/rover_localisation/*/contract.yaml")
    files = sorted([*src.glob("*/*/contract.yaml"), *nested])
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
