#!/usr/bin/env python3
"""Compare the contract.yaml files of all packages with one another.

- A topic, service or action has one type in every contract.
- A subscribed topic is published by some contract, or a subscriber entry says where it comes
  from: `source:` for something outside the contracts (an operator, a driver, a simulator) or
  `gap:` for a publisher that is still to be written. Either one on a published topic is stale.
- A `*` in a name stands for one segment. A subscribed name counts as published when any
  publisher's name could name the same topic, and all names that could match have one type.
"""

import sys
from collections import defaultdict
from pathlib import Path

import yaml
from contract_check import source_files

REPO = Path(__file__).resolve().parents[4]
sys.path.append(str(REPO / "src" / "tests" / "support" / "rover_test_utils" / "rover_test_utils"))
from name_pattern import NamePattern  # noqa: E402

PUBLISHING = ("publishes", "bridged_from_gazebo")
SIDES = (*PUBLISHING, "subscribes", "services", "actions")


def entries(root):
    """(package, side, name, entry) of every entry of every contract."""
    for path in source_files(root, "contract.yaml"):
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        for side in SIDES:
            for entry in data.get(side) or []:
                name = str(entry.get("topic") or entry.get("name")).lstrip("/")
                yield path.parent.name, side, name, entry


def type_clashes(types):
    """Problems of names with several types, also across names that could name one thing."""
    errors = []
    for (_, name), found in sorted(types.items()):
        if len(found) > 1:
            shown = ", ".join(f"{t} in {sorted(p)}" for t, p in sorted(found.items()))
            errors.append(f"{name} has several types: {shown}")
    keys = sorted(types)
    for i, (kind, name) in enumerate(keys):
        for other_kind, other in keys[i + 1 :]:
            patterns = NamePattern.is_pattern(name) or NamePattern.is_pattern(other)
            if kind != other_kind or not patterns or not NamePattern.could_match(name, other):
                continue
            both = {**types[(kind, name)], **types[(kind, other)]}
            if len(types[(kind, name)]) == 1 and len(types[(kind, other)]) == 1 and len(both) > 1:
                one, two = (next(iter(types[(kind, n)])) for n in (name, other))
                errors.append(f"{name} and {other} can be one name, types {one} and {two}")
    return errors


def published_by_any(name, published):
    return any(NamePattern.could_match(name, other) for other in published)


def problems(root):
    types = defaultdict(lambda: defaultdict(set))  # (kind, name) -> type -> packages
    published, subscribed = set(), defaultdict(list)
    for package, side, name, entry in entries(root):
        kind = side if side in ("services", "actions") else "topic"
        types[(kind, name)][entry.get("type")].add(package)
        if side in PUBLISHING:
            published.add(name)
        elif side == "subscribes":
            subscribed[name].append((package, entry))
    errors = type_clashes(types)
    for name, found in sorted(subscribed.items()):
        declared = any("source" in e or "gap" in e for _, e in found)
        who = sorted({p for p, _ in found})
        has_publisher = published_by_any(name, published)
        if not has_publisher and not declared:
            errors.append(f"{name} is subscribed and no contract publishes it ({who})")
        if has_publisher and declared:
            errors.append(f"{name} has a publisher, remove source: or gap: ({who})")
    return errors


def main():
    errors = problems(REPO)
    for e in errors:
        print("wiring_check:", e)
    print(f"wiring_check: {len(errors)} problems")
    if errors:
        print(
            "fix: add the publisher to a contract.yaml, or give the subscriber entry "
            "source: or gap:"
        )
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
