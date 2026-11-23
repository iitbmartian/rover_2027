#!/usr/bin/env python3
"""Check contract/*.yaml files: required keys, valid status, and a matching package if active."""

import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parent.parent
STATUSES = {"planned", "active", "deprecated"}
ENDPOINT_KEYS = {"topic", "type"}


def check(path):
    data = yaml.safe_load(path.read_text()) or {}
    errors = []
    if data.get("package") != path.stem:
        errors.append(f"{path.name}: 'package' must equal the file name ({path.stem})")
    if data.get("status") not in STATUSES:
        errors.append(f"{path.name}: status must be one of {sorted(STATUSES)}")
    for side in ("subscribes", "publishes"):
        for item in data.get(side) or []:
            missing = ENDPOINT_KEYS - set(item)
            if missing:
                errors.append(f"{path.name}: {side} entry missing {sorted(missing)}")
            elif str(item["topic"]).startswith("/"):
                errors.append(f"{path.name}: use relative topic names, got {item['topic']}")
    if data.get("status") == "active":
        pkg_dirs = [p for p in (REPO / "src").glob(f"*/{path.stem}/package.xml")]
        if not pkg_dirs:
            errors.append(f"{path.name}: status active but no package named {path.stem} in src")
    return errors


def main():
    files = sorted(p for p in (REPO / "contract").glob("*.yaml") if not p.name.startswith("_"))
    errors = [e for f in files for e in check(f)]
    for e in errors:
        print("contract_check:", e)
    print(f"contract_check: checked {len(files)} files, {len(errors)} errors")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
